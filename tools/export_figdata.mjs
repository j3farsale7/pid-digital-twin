// Runs the engine on the scenarios used for the README figures and tables
// and writes all the numbers as JSON. Usage: node tools/export_figdata.mjs out.json
import { writeFileSync } from 'node:fs';
import * as E from '../src/engine/index.js';

const A = a => Array.from(a);
const out = {};
const quiet = cfg => ({ ...cfg, sensor: { ...cfg.sensor, noiseStd: 0 } });

// 1. default step responses: real plant (with friction for the motors) vs twin
out.steps = {};
for (const id of Object.keys(E.PLANTS)) {
  const cfg = E.defaultConfig(id);
  const realCfg = { ...cfg, plantParams: id === 'thermal' ? { Ca: 1.2 * 8e4 } : { Tc: 2e-3 } };
  const real = E.simulate(realCfg);
  const twin = E.simulate({ ...cfg, plantMode: 'linear', observer: { enabled: false } });
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const fa = E.loopAnalysis(spec, { ...E.PID_DEFAULTS, ...cfg.pid }, cfg.Ts);
  out.steps[id] = {
    name: E.PLANTS[id].name, unit: E.PLANTS[id].output.unit, uunit: E.PLANTS[id].input.unit, Ts: cfg.Ts, pid: cfg.pid,
    t: A(real.t), r: A(real.r), yReal: A(real.y), ymReal: A(real.ym), uReal: A(real.u), yTwin: A(twin.y), uTwin: A(twin.u),
    mReal: E.metricsForRun(cfg, real), mTwin: E.metricsForRun(cfg, twin),
    margins: { gm: fa.gm, pm: fa.pm, wgc: fa.wgc, wpc: fa.wpc, ms: fa.ms },
    bode: { w: A(fa.w), mag: A(fa.magDb), ph: A(fa.phaseDeg) },
    realChange: id === 'thermal' ? 'air heat capacity +20 %' : 'Coulomb friction 2 mN m',
  };
}

// 2. anti-windup comparison on the heated room (heater saturates during warm up)
out.antiwindup = {};
for (const aw of ['none', 'clamp', 'backcalc']) {
  const cfg = quiet(E.defaultConfig('thermal'));
  cfg.disturbance = []; cfg.pid.antiWindup = aw; cfg.T = 5400;
  const run = E.simulate(cfg);
  out.antiwindup[aw] = { t: A(run.t), y: A(run.y), u: A(run.u), I: null, m: E.metricsForRun(cfg, run) };
}

// 3. digital twin residual: scripted faults on the speed loop
{
  const cfg = E.defaultConfig('motor_speed');
  const live = new E.LiveTwin(cfg);
  const thr = E.PLANTS.motor_speed.defaults.alarm;
  live.alarm.threshold = thr;
  live.setSetpoint(1000);
  const events = [
    { t: 0.25, label: 'load torque 20 mN m', clear: false, act: () => live.setDisturbance(0.02) },
    { t: 0.45, label: 'load removed', clear: true, act: () => live.setDisturbance(0) },
    { t: 0.60, label: 'sensor bias +60 rpm', clear: false, act: () => { live.sensor.bias = 60; } },
    { t: 0.75, label: 'sensor bias cleared', clear: true, act: () => { live.sensor.bias = 0; } },
    { t: 0.90, label: 'driver gain drops to 70 %', clear: false, act: () => live.setPlantParams({ ka: 0.7 }) },
  ];
  const TEND = 1.2;
  const rec = { t: [], r: [], ym: [], yTwin: [], u: [], residual: [], resFilt: [], alarm: [] };
  const N = Math.round(TEND / cfg.Ts);
  let ei = 0;
  for (let k = 0; k < N; k++) {
    const t = k * cfg.Ts;
    while (ei < events.length && t >= events[ei].t - 1e-12) events[ei++].act();
    const s = live.step();
    for (const key of Object.keys(rec)) rec[key].push(key === 'alarm' ? (s.alarm ? 1 : 0) : s[key]);
  }
  // detection delay for each event: first alarm sample after the event
  const det = events.map((e, i) => {
    const end = i + 1 < events.length ? events[i + 1].t : TEND;
    const clearing = e.clear;
    const k = rec.t.findIndex((t, j) => t >= e.t && t < end && (clearing ? !rec.alarm[j] : rec.alarm[j]));
    let active = 0;
    rec.t.forEach((t, j) => { if (t >= e.t && t < end && rec.alarm[j]) active += cfg.Ts; });
    return { event: e.label, t: e.t, kind: clearing ? 'alarm clears after' : 'detected after', delay: k >= 0 ? rec.t[k] - e.t : null, active };
  });
  let falseAlarms = 0;
  for (let j = 0; j < rec.t.length; j++) if (rec.t[j] < 0.25 && rec.t[j] > 0.05 && rec.alarm[j]) falseAlarms++;
  out.residual = { ...rec, events: events.map(e => ({ t: e.t, label: e.label })), threshold: thr, detection: det, falseAlarms };
}

// 4. relay autotune vs exact ultimate point, and the tuned responses
out.autotune = {};
for (const id of Object.keys(E.PLANTS)) {
  const cfg = E.defaultConfig(id);
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const ex = E.ultimate(spec, cfg.Ts);
  const eps = cfg.sensor.noiseStd * 2 + cfg.sensor.quant * 0.5;
  const T = id === 'thermal' ? 20000 : cfg.T * 3;
  const relNoisy = E.relayExperiment(cfg, spec, { eps, T, hFrac: 0.9 });
  const relClean = E.relayExperiment({ ...cfg, plantMode: 'linear', sensor: { noiseStd: 0, quant: 0, bias: 0, seed: 1 } }, spec, { eps: 0, T, hFrac: 0.9 });
  const rules = {};
  for (const rule of Object.keys(E.TUNING_RULES)) {
    if (!relNoisy.ok) break;
    const g = E.gainsFromUltimate(relNoisy.Ku, relNoisy.Tu, rule, cfg.Ts);
    const c2 = { ...cfg, pid: { ...cfg.pid, ...g }, disturbance: [] };
    const run = E.simulate(c2);
    const fa = E.loopAnalysis(spec, { ...E.PID_DEFAULTS, ...c2.pid }, cfg.Ts);
    rules[rule] = { name: E.TUNING_RULES[rule].name, gains: g, m: E.metricsForRun(c2, run), pm: fa.pm, gm: fa.gm, t: A(run.t), y: A(run.y) };
  }
  out.autotune[id] = {
    exact: ex,
    clean: { Ku: relClean.Ku, Tu: relClean.Tu, ok: relClean.ok },
    noisy: { Ku: relNoisy.Ku, Tu: relNoisy.Tu, ok: relNoisy.ok, eps, t: A(relNoisy.t), y: A(relNoisy.y), u: A(relNoisy.u), r: relNoisy.r },
    rules,
  };
}

// 5. identification: fit vs sensor noise, and one validation trace
out.ident = { sweep: {}, trace: null };
const IDO = { motor_speed: { na: 3, nb: 3, nk: 1, hold: 4, N: 2000 }, thermal: { na: 2, nb: 2, nk: 5, hold: 80, N: 4000, ampFrac: 0.9 } };
for (const id of Object.keys(IDO)) {
  const base = E.defaultConfig(id);
  const spec = E.LinearModel.fromPlant(id, {}, base.Ts).spec();
  const noise0 = E.PLANTS[id].defaults.noiseStd;
  out.ident.sweep[id] = [0, 0.5, 1, 2, 4].map(f => {
    const cfg = { ...base, sensor: { ...base.sensor, noiseStd: noise0 * f, quant: f === 0 ? 0 : base.sensor.quant } };
    const r = E.identify(cfg, spec, IDO[id]);
    // compare identified and true step responses (twin model as reference)
    const T = base.T;
    const sim = s => E.simulate({ ...base, plantMode: 'linear', useModelAsPlant: true, modelSpec: s, observer: { enabled: false }, sensor: { noiseStd: 0, quant: 0, bias: 0, seed: 1 }, disturbance: [], T });
    const mi = E.metricsForRun(base, sim(r.spec)), mt = E.metricsForRun(base, sim(spec));
    return { noiseStd: noise0 * f, quant: cfg.sensor.quant, fit: r.fit, osId: mi.overshoot, osTrue: mt.overshoot, tsId: mi.settlingTime, tsTrue: mt.settlingTime };
  });
  if (id === 'motor_speed') {
    const r = E.identify(base, spec, IDO[id]);
    out.ident.trace = { t: A(r.y).slice(r.half).map((_, k) => (k + r.half) * base.Ts), y: A(r.y).slice(r.half), yhat: A(r.yhat), fit: r.fit, model: r.model };
  }
}

writeFileSync(process.argv[2], JSON.stringify(out));
