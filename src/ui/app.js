// Web front end of the digital twin. All numerics live in src/engine; this
// file only wires controls, the animation loop and the plots together.
import * as E from '../engine/index.js';
import { Plot, fmt } from './plot.js';

const $ = id => document.getElementById(id);
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

// ------------------------------------------------------------ per plant UI setup
const UI = {
  motor_speed: {
    ts: [0.25e-3, 0.5e-3, 1e-3, 2e-3, 5e-3], spf: 2, window: 0.6,
    setpoint: { min: -2000, max: 2000, step: 10, v: 1000 },
    dist: { on: 0.02, label: ['Apply load torque', 'Remove load'] },
    real: [['J', 'Load inertia (x nominal)', 0.5, 4, 'scale'], ['Tc', 'Coulomb friction (N m)', 0, 0.01, 'abs'], ['ka', 'Driver health (actuator gain)', 0.3, 1, 'abs']],
    ident: { na: 3, nb: 3, nk: 1, hold: 4, N: 2000 },
  },
  motor_position: {
    ts: [0.25e-3, 0.5e-3, 1e-3, 2e-3, 5e-3], spf: 2, window: 1.0,
    setpoint: { min: -180, max: 180, step: 1, v: 90 },
    dist: { on: 0.02, label: ['Apply load torque', 'Remove load'] },
    real: [['J', 'Load inertia (x nominal)', 0.5, 4, 'scale'], ['Tc', 'Coulomb friction (N m)', 0, 0.01, 'abs'], ['ka', 'Driver health (actuator gain)', 0.3, 1, 'abs']],
    ident: { na: 3, nb: 3, nk: 1, hold: 4, N: 2000 },
  },
  thermal: {
    ts: [1, 2, 5, 10, 20], spf: 3, window: 10800,
    setpoint: { min: 10, max: 28, step: 0.5, v: 21 },
    dist: { on: -1500, label: ['Open window (-1.5 kW)', 'Close window'] },
    real: [['Ca', 'Air heat capacity (x nominal)', 0.5, 3, 'scale'], ['Rinf', 'Draughts: infiltration R (x nominal)', 0.3, 2, 'scale'], ['ka', 'Heater efficiency', 0.3, 1, 'abs']],
    ident: { na: 2, nb: 2, nk: 5, hold: 80, N: 4000, ampFrac: 0.9 },
  },
};

const state = {
  plant: 'motor_speed', cfg: null, live: null, running: true, distOn: false,
  ident: null, prevStep: null, hist: null, angle: 0, realScale: {},
};

// ------------------------------------------------------------ slider helpers
function logSlider(container, { label, min, max, value, allowZero = false, unit = '', onInput }) {
  const el = document.createElement('div');
  el.className = 'slider';
  el.innerHTML = `<div class="top"><span>${label}</span><span class="val"></span></div><input type="range" min="0" max="1000" step="1">`;
  const input = el.querySelector('input'), val = el.querySelector('.val');
  const lo = Math.log(min), hi = Math.log(max);
  const toPos = v => (allowZero && v <= 0 ? 0 : Math.round(((Math.log(Math.min(max, Math.max(min, v))) - lo) / (hi - lo)) * 1000));
  const fromPos = p => (allowZero && +p === 0 ? 0 : Math.exp(lo + (p / 1000) * (hi - lo)));
  const show = v => { val.textContent = `${fmt(v, 3)} ${unit}`; };
  const api = {
    el,
    get: () => fromPos(input.value),
    set: v => { input.value = toPos(v); show(v); },
  };
  input.addEventListener('input', () => { const v = fromPos(input.value); show(v); onInput(v); });
  api.set(value);
  container.appendChild(el);
  return api;
}

function linSlider(container, { label, min, max, step, value, unit = '', onInput }) {
  const el = document.createElement('div');
  el.className = 'slider';
  el.innerHTML = `<div class="top"><span>${label}</span><span class="val"></span></div><input type="range">`;
  const input = el.querySelector('input'), val = el.querySelector('.val');
  Object.assign(input, { min, max, step, value });
  const show = v => { val.textContent = `${fmt(+v, 4)} ${unit}`; };
  show(value);
  input.addEventListener('input', () => { show(input.value); onInput(+input.value); });
  container.appendChild(el);
  return { el, set: v => { input.value = v; show(v); }, get: () => +input.value };
}

// ------------------------------------------------------------ plots
const plots = {
  liveY: new Plot($('live-y'), { xlabel: 'time', ylabel: '' }),
  liveU: new Plot($('live-u'), { xlabel: 'time', ylabel: '' }),
  liveR: new Plot($('live-r'), { xlabel: 'time', ylabel: 'residual' }),
  stepY: new Plot($('step-y'), { xlabel: 'time', ylabel: '' }),
  stepU: new Plot($('step-u'), { xlabel: 'time', ylabel: '' }),
  bodeM: new Plot($('bode-m'), { xlabel: 'frequency (rad/s)', ylabel: '|L| (dB)', logx: true }),
  bodeP: new Plot($('bode-p'), { xlabel: 'frequency (rad/s)', ylabel: 'phase (deg)', logx: true }),
  relay: new Plot($('relay'), { xlabel: 'time', ylabel: '' }),
  ident: new Plot($('ident-plot'), { xlabel: 'time', ylabel: '' }),
};

// ------------------------------------------------------------ building the controls
let sliders = {};

function twinSpec() {
  const cfg = state.cfg;
  if ($('use-ident').checked && state.ident?.ok) return state.ident.spec;
  return E.LinearModel.fromPlant(cfg.plant, cfg.modelParams, cfg.Ts).spec();
}

function buildControls() {
  const id = state.plant, def = E.PLANTS[id], ui = UI[id], cfg = state.cfg;
  const pidBox = $('pid-sliders'); pidBox.innerHTML = '';
  const pd = def.defaults.pid;
  const gain = (key, label, unit) => logSlider(pidBox, {
    label, min: (pd[key] || pd.Kp * (key === 'Kd' ? def.defaults.Ts * 5 : 1)) / 30,
    max: (pd[key] || pd.Kp * (key === 'Kd' ? def.defaults.Ts * 5 : 1)) * 30,
    value: cfg.pid[key], allowZero: key !== 'Kp' && key !== 'Tf', unit,
    onInput: v => { cfg.pid[key] = v; pidChanged(); },
  });
  const uu = def.input.unit, yu = def.output.unit;
  sliders.Kp = gain('Kp', 'Kp', `${uu}/${yu}`);
  sliders.Ki = gain('Ki', 'Ki', `${uu}/(${yu} s)`);
  sliders.Kd = gain('Kd', 'Kd', `${uu} s/${yu}`);
  sliders.Tf = gain('Tf', 'Derivative filter Tf', 's');
  sliders.b = linSlider(pidBox, { label: 'Setpoint weight b (P)', min: 0, max: 1, step: 0.05, value: cfg.pid.b, onInput: v => { cfg.pid.b = v; pidChanged(); } });
  sliders.c = linSlider(pidBox, { label: 'Setpoint weight c (D)', min: 0, max: 1, step: 0.05, value: cfg.pid.c, onInput: v => { cfg.pid.c = v; pidChanged(); } });

  $('ts').innerHTML = ui.ts.map(t => `<option value="${t}" ${t === cfg.Ts ? 'selected' : ''}>${t >= 1 ? t + ' s' : t * 1000 + ' ms'}</option>`).join('');
  $('aw').value = cfg.pid.antiWindup;
  $('integ').value = cfg.pid.integrator;

  const plantBox = $('plant-sliders'); plantBox.innerHTML = '';
  state.realScale = {};
  for (const [key, label, min, max, kind] of ui.real) {
    const nominal = def.params[key];
    linSlider(plantBox, {
      label, min, max, step: (max - min) / 200, value: kind === 'scale' ? 1 : nominal,
      onInput: v => {
        cfg.plantParams[key] = kind === 'scale' ? nominal * v : v;
        state.live.setPlantParams({ [key]: cfg.plantParams[key] });
        analysisChanged();
      },
    });
  }
  const noiseMax = Math.max(def.defaults.noiseStd * 10, (def.defaults.range[1] - def.defaults.range[0]) / 200);
  linSlider(plantBox, {
    label: `Sensor noise std (${yu})`, min: 0, max: noiseMax, step: noiseMax / 200, value: cfg.sensor.noiseStd,
    onInput: v => { cfg.sensor.noiseStd = v; state.live.sensor.noiseStd = v; analysisChanged(); },
  });
  const biasMax = (def.defaults.range[1] - def.defaults.range[0]) / 40;
  linSlider(plantBox, {
    label: `Sensor bias fault (${yu})`, min: -biasMax, max: biasMax, step: biasMax / 100, value: 0,
    onInput: v => { cfg.sensor.bias = v; state.live.sensor.bias = v; analysisChanged(); },
  });

  const twinBox = $('twin-sliders'); twinBox.innerHTML = '';
  linSlider(twinBox, {
    label: `Residual alarm threshold (${yu})`, min: 0, max: def.defaults.alarm * 5, step: def.defaults.alarm / 20, value: def.defaults.alarm,
    onInput: v => { state.alarmThreshold = v; state.live.alarm.threshold = v; },
  });
  state.alarmThreshold = def.defaults.alarm;

  const liveBox = $('live-sliders'); liveBox.innerHTML = '';
  sliders.sp = linSlider(liveBox, {
    label: `Setpoint (${yu})`, ...ui.setpoint, value: ui.setpoint.v,
    onInput: v => state.live.setSetpoint(v),
  });
  sliders.spf = linSlider(liveBox, {
    label: 'Simulation speed (samples per frame)', min: 1, max: 40, step: 1, value: ui.spf,
    onInput: v => { state.spf = v; updateSpeedLabel(); },
  });
  state.spf = ui.spf;
  $('dist').textContent = ui.dist.label[0];
}

function updateSpeedLabel() {
  const factor = (state.spf * state.cfg.Ts * 60);
  sliders.spf.el.querySelector('.top span').textContent = `Simulation speed (${fmt(factor, 2)}x real time)`;
}

// ------------------------------------------------------------ live twin
function resetLive() {
  const cfg = state.cfg, ui = UI[state.plant];
  const liveCfg = { ...cfg, observer: { ...cfg.observer, enabled: $('observer').checked } };
  state.live = new E.LiveTwin(liveCfg);
  state.live.alarm.threshold = state.alarmThreshold;
  state.live.setSetpoint(sliders.sp.get());
  state.live.setDisturbance(state.distOn ? ui.dist.on : 0);
  const N = Math.round(ui.window / cfg.Ts);
  state.hist = { N, n: 0, keys: ['t', 'r', 'y', 'ym', 'yTwin', 'u', 'residual', 'resFilt'] };
  for (const k of state.hist.keys) state.hist[k] = new Float64Array(N);
  state.angle = 0;
}

function pushHist(s) {
  const h = state.hist;
  if (h.n === h.N) {
    for (const k of h.keys) h[k].copyWithin(0, 1);
    h.n--;
  }
  for (const k of h.keys) h[k][h.n] = s[k];
  h.n++;
}

function frame() {
  if (state.running && state.live) {
    let s;
    for (let i = 0; i < state.spf; i++) { s = state.live.step(); pushHist(s); integrateAngle(s); }
    state.lastSample = s;
    drawLive();
  }
  requestAnimationFrame(frame);
}

function integrateAngle(s) {
  if (state.plant === 'motor_speed') state.angle += (s.y / 60) * 2 * Math.PI * state.cfg.Ts;
}

function drawLive() {
  const h = state.hist, def = E.PLANTS[state.plant], s = state.lastSample;
  const tu = state.plant === 'thermal' ? 60 : 1;
  const t = h.t.map(v => v / tu);
  const xl = state.plant === 'thermal' ? 'time (min)' : 'time (s)';
  plots.liveY.o.xlabel = xl; plots.liveY.o.ylabel = `${def.output.label} (${def.output.unit})`;
  plots.liveU.o.xlabel = xl; plots.liveU.o.ylabel = `${def.input.unit}`;
  plots.liveR.o.xlabel = xl;
  plots.liveY.set([
    { x: t, y: h.r, n: h.n, color: css('--c5'), label: 'setpoint', dash: [5, 4] },
    { x: t, y: h.ym, n: h.n, color: css('--c1'), label: 'measured' },
    { x: t, y: h.yTwin, n: h.n, color: css('--c2'), label: 'twin prediction', dash: [2, 2] },
  ]);
  plots.liveU.set([{ x: t, y: h.u, n: h.n, color: css('--c3'), label: def.input.label }],
    { hlines: [{ y: state.cfg.pid.umin }, { y: state.cfg.pid.umax }] });
  const th = state.alarmThreshold;
  plots.liveR.set([
    { x: t, y: h.residual, n: h.n, color: css('--c5'), label: 'innovation', alpha: 0.5, width: 1 },
    { x: t, y: h.resFilt, n: h.n, color: css('--c4'), label: 'filtered' },
  ], { bands: [{ y0: -th, y1: th, color: 'rgba(21,128,61,0.08)' }], hlines: [{ y: th, color: css('--bad') }, { y: -th, color: css('--bad') }] });
  const badge = $('alarm');
  badge.className = 'badge ' + (s.alarm ? 'bad' : 'ok');
  badge.textContent = s.alarm ? 'ANOMALY: plant differs from twin' : 'twin agrees';
  drawAnim(s);
}

function drawAnim(s) {
  const c = $('anim'), ctx = c.getContext('2d'), dpr = window.devicePixelRatio || 1;
  const W = c.clientWidth, H = c.clientHeight;
  c.width = W * dpr; c.height = H * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  const fg = css('--fg'), muted = css('--muted'), acc = css('--c1');
  const def = E.PLANTS[state.plant];
  const cx = W / 2, cy = H / 2 - 10, R = Math.min(W, H) * 0.36;
  if (state.plant === 'thermal') {
    // room with wall colour by temperature and a heater bar
    const T = s.y, frac = Math.max(0, Math.min(1, (T - 5) / 25));
    const col = `hsl(${220 - 220 * frac}, 70%, 55%)`;
    ctx.fillStyle = col; ctx.globalAlpha = 0.25; ctx.fillRect(cx - R, cy - R * 0.8, 2 * R, 1.6 * R); ctx.globalAlpha = 1;
    ctx.strokeStyle = fg; ctx.lineWidth = 6; ctx.strokeRect(cx - R, cy - R * 0.8, 2 * R, 1.6 * R);
    ctx.lineWidth = 1;
    const uf = (s.u - state.cfg.pid.umin) / (state.cfg.pid.umax - state.cfg.pid.umin);
    ctx.fillStyle = `rgba(234,88,12,${0.2 + 0.8 * uf})`;
    ctx.fillRect(cx - R * 0.7, cy + R * 0.55, R * 1.4 * uf, 10);
    ctx.strokeStyle = muted; ctx.strokeRect(cx - R * 0.7, cy + R * 0.55, R * 1.4, 10);
    if (state.distOn) { ctx.fillStyle = '#7dd3fc'; ctx.fillRect(cx + R - 3, cy - R * 0.4, 6, R * 0.6); }
    ctx.fillStyle = fg; ctx.font = '600 28px system-ui'; ctx.textAlign = 'center';
    ctx.fillText(`${s.y.toFixed(1)} °C`, cx, cy);
    ctx.font = '12px system-ui'; ctx.fillStyle = muted;
    ctx.fillText(`setpoint ${s.r.toFixed(1)} °C`, cx, cy + 22);
    ctx.fillText(`heater ${s.u.toFixed(0)} W`, cx, cy + 40);
  } else {
    const ang = state.plant === 'motor_speed' ? state.angle : (s.y * Math.PI) / 180;
    ctx.strokeStyle = muted; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(cx, cy, R, 0, 2 * Math.PI); ctx.stroke();
    if (state.plant === 'motor_position') {
      const ra = (s.r * Math.PI) / 180;
      ctx.strokeStyle = css('--c5'); ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + R * Math.sin(ra), cy - R * Math.cos(ra)); ctx.stroke();
      ctx.setLineDash([]);
    }
    for (let k = 0; k < 6; k++) {
      const a = ang + (k * Math.PI) / 3;
      ctx.strokeStyle = k === 0 ? acc : muted; ctx.lineWidth = k === 0 ? 5 : 2;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + R * 0.92 * Math.sin(a), cy - R * 0.92 * Math.cos(a)); ctx.stroke();
    }
    ctx.fillStyle = fg; ctx.beginPath(); ctx.arc(cx, cy, 8, 0, 2 * Math.PI); ctx.fill();
  }
  $('readout').textContent = `${def.output.label}: ${fmt(s.y, 4)} ${def.output.unit}   ${def.input.label}: ${fmt(s.u, 3)} ${def.input.unit}`;
}

// ------------------------------------------------------------ step analysis
let analysisTimer = null;
function analysisChanged() {
  clearTimeout(analysisTimer);
  analysisTimer = setTimeout(runAnalysis, 120);
}

function pidChanged() {
  if (state.live) state.live.setPid(state.cfg.pid);
  analysisChanged();
}

function runAnalysis() {
  const cfg = state.cfg, def = E.PLANTS[state.plant];
  const spec = twinSpec();
  const real = E.simulate({ ...cfg, plantMode: 'nonlinear', observer: { enabled: false } });
  const twinCfg = { ...cfg, plantMode: 'linear', modelSpec: spec, useModelAsPlant: true, observer: { enabled: false } };
  if (!($('use-ident').checked && state.ident?.ok)) { delete twinCfg.modelSpec; twinCfg.plantParams = cfg.modelParams; }
  const twin = E.simulate(twinCfg);
  const tu = state.plant === 'thermal' ? 60 : 1;
  const xl = state.plant === 'thermal' ? 'time (min)' : 'time (s)';
  const t = Array.from(real.t, v => v / tu);
  const series = [];
  if (state.prevStep) series.push({ x: state.prevStep.t, y: state.prevStep.y, color: css('--c5'), alpha: 0.35 });
  series.push({ x: t, y: real.r, color: css('--c5'), dash: [5, 4], label: 'setpoint' });
  series.push({ x: t, y: real.y, color: css('--c1'), label: 'real plant' });
  series.push({ x: t, y: twin.y, color: css('--c2'), dash: [3, 3], label: 'twin model' });
  plots.stepY.o.xlabel = xl; plots.stepY.o.ylabel = `${def.output.unit}`;
  plots.stepY.set(series);
  plots.stepU.o.xlabel = xl; plots.stepU.o.ylabel = def.input.unit;
  plots.stepU.set([{ x: t, y: real.u, color: css('--c3'), label: 'real plant input' }, { x: t, y: twin.u, color: css('--c2'), dash: [3, 3], label: 'twin input' }]);
  state.prevStepPending = { t, y: Array.from(real.y) };

  const mr = E.metricsForRun(cfg, real), mt = E.metricsForRun(cfg, twin);
  const sec = v => (state.plant === 'thermal' ? `${fmt(v / 60, 3)} min` : `${fmt(v * 1000, 3)} ms`);
  const rows = [
    ['Rise time (10 to 90 %)', sec(mr.riseTime), sec(mt.riseTime)],
    ['Overshoot', `${fmt(mr.overshoot, 3)} %`, `${fmt(mt.overshoot, 3)} %`],
    ['Settling time (2 %)', Number.isFinite(mr.settlingTime) ? sec(mr.settlingTime) : 'not settled', Number.isFinite(mt.settlingTime) ? sec(mt.settlingTime) : 'not settled'],
    ['Steady state error', `${fmt(mr.ess, 3)} ${def.output.unit}`, `${fmt(mt.ess, 3)} ${def.output.unit}`],
    ['IAE', fmt(mr.iae, 4), fmt(mt.iae, 4)],
    ['Peak input', `${fmt(mr.umax, 3)} ${def.input.unit}`, `${fmt(mt.umax, 3)} ${def.input.unit}`],
    ['Input total variation', fmt(mr.tv, 4), fmt(mt.tv, 4)],
  ];
  $('metrics').innerHTML = '<tr><th></th><th>Real plant</th><th>Twin model</th></tr>' + rows.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td><td>${r[2]}</td></tr>`).join('');

  const fa = E.loopAnalysis(spec, { ...E.PID_DEFAULTS, ...cfg.pid }, cfg.Ts);
  plots.bodeM.set([{ x: fa.w, y: fa.magDb, color: css('--c1'), label: '|L|' }], {
    hlines: [{ y: 0 }], vlines: [isFinite(fa.wgc) && { x: fa.wgc, color: css('--c3') }, isFinite(fa.wpc) && { x: fa.wpc, color: css('--c2') }].filter(Boolean),
  });
  plots.bodeP.set([{ x: fa.w, y: fa.phaseDeg, color: css('--c4'), label: 'phase L' }], {
    hlines: [{ y: -180 }], vlines: [isFinite(fa.wgc) && { x: fa.wgc, color: css('--c3') }, isFinite(fa.wpc) && { x: fa.wpc, color: css('--c2') }].filter(Boolean),
  });
  const kpi = (k, v) => `<div class="kpi"><div class="k">${k}</div><div class="v">${v}</div></div>`;
  $('margins').innerHTML = [
    kpi('Gain margin', isFinite(fa.gm) ? `${fmt(fa.gm, 3)} dB` : 'infinite'),
    kpi('Phase margin', isFinite(fa.pm) ? `${fmt(fa.pm, 3)} deg` : 'n/a'),
    kpi('Crossover', isFinite(fa.wgc) ? `${fmt(fa.wgc, 3)} rad/s` : 'n/a'),
    kpi('Peak sensitivity Ms', `${fmt(fa.ms, 3)} (${fmt(fa.msDb, 2)} dB)`),
  ].join('');
}

// commit the current step plot as the grey "previous" trace when a slider is released
document.addEventListener('change', e => {
  if (e.target.type === 'range' && state.prevStepPending) state.prevStep = state.prevStepPending;
});

// ------------------------------------------------------------ autotune
function runTune() {
  const cfg = state.cfg, def = E.PLANTS[state.plant];
  const spec = twinSpec();
  const noise = cfg.sensor.noiseStd * 2 + cfg.sensor.quant * 0.5;
  const T = state.plant === 'thermal' ? 20000 : cfg.T * 3;
  const rel = E.relayExperiment({ ...cfg, plantMode: 'nonlinear' }, spec, { eps: noise, T, hFrac: 0.9 });
  const tu = state.plant === 'thermal' ? 60 : 1;
  const t = Array.from(rel.t, v => v / tu);
  plots.relay.o.xlabel = state.plant === 'thermal' ? 'time (min)' : 'time (s)';
  plots.relay.o.ylabel = def.output.unit;
  plots.relay.set([{ x: t, y: rel.y, color: css('--c1'), label: 'measured output' }], { hlines: [{ y: rel.r }] });
  const out = $('tune-out');
  if (!rel.ok) { out.innerHTML = `<p class="hint">${rel.reason || 'No sustained oscillation.'} Reduce the sensor noise or change the sample time.</p>`; return; }
  const ex = E.ultimate(spec, cfg.Ts);
  let html = `<p class="hint">Relay: Ku = ${fmt(rel.Ku, 4)}, Tu = ${fmt(rel.Tu, 4)} s. Exact from the twin model: Ku = ${fmt(ex.Ku, 4)}, Tu = ${fmt(ex.Tu, 4)} s.</p>`;
  html += '<table class="metrics"><tr><th>Rule</th><th>Kp</th><th>Ki</th><th>Kd</th><th>Overshoot</th><th></th></tr>';
  for (const [key, rule] of Object.entries(E.TUNING_RULES)) {
    const g = E.gainsFromUltimate(rel.Ku, rel.Tu, key, cfg.Ts);
    const c2 = { ...cfg, pid: { ...cfg.pid, ...g }, plantMode: 'nonlinear', observer: { enabled: false } };
    const m = E.metricsForRun(c2, E.simulate(c2));
    html += `<tr><td>${rule.name}</td><td>${fmt(g.Kp, 3)}</td><td>${fmt(g.Ki, 3)}</td><td>${fmt(g.Kd, 3)}</td><td>${fmt(m.overshoot, 3)} %</td><td><button data-rule="${key}">Apply</button></td></tr>`;
  }
  out.innerHTML = html + '</table>';
  out.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
    const g = E.gainsFromUltimate(rel.Ku, rel.Tu, b.dataset.rule, cfg.Ts);
    Object.assign(cfg.pid, g);
    for (const k of ['Kp', 'Ki', 'Kd', 'Tf']) sliders[k].set(cfg.pid[k]);
    state.prevStep = state.prevStepPending;
    pidChanged();
  }));
}

// ------------------------------------------------------------ identification
function runIdent() {
  const cfg = state.cfg, def = E.PLANTS[state.plant];
  const o = { ...UI[state.plant].ident };
  if (state.plant === 'thermal') o.nk = Math.round((cfg.plantParams.delay ?? def.params.delay) / cfg.Ts) + 1;
  const res = E.identify(cfg, E.LinearModel.fromPlant(cfg.plant, cfg.modelParams, cfg.Ts).spec(), o);
  state.ident = res;
  const out = $('ident-out');
  if (!res.ok) { out.textContent = res.reason; return; }
  const tu = state.plant === 'thermal' ? 60 : 1;
  const t = Array.from({ length: res.y.length - res.half }, (_, k) => ((k + res.half) * cfg.Ts) / tu);
  plots.ident.o.xlabel = state.plant === 'thermal' ? 'time (min)' : 'time (s)';
  plots.ident.o.ylabel = def.output.unit;
  plots.ident.set([
    { x: t, y: res.y.slice(res.half), color: css('--c1'), label: 'measured (validation)' },
    { x: t, y: res.yhat, color: css('--c2'), dash: [3, 3], label: 'ARX simulation' },
  ]);
  const m = res.model;
  out.innerHTML = `ARX(${m.na}, ${m.nb}, ${m.nk}) fit on validation data: <b>${fmt(res.fit, 4)} %</b>. a = [${m.a.map(v => fmt(v, 4)).join(', ')}], b = [${m.b.map(v => fmt(v, 4)).join(', ')}].`;
  $('use-ident').disabled = false;
}

// ------------------------------------------------------------ wiring
function loadPlant(id) {
  state.plant = id;
  state.cfg = E.defaultConfig(id);
  state.ident = null; state.prevStep = null; state.distOn = false;
  $('use-ident').checked = false; $('use-ident').disabled = true;
  $('tune-out').innerHTML = ''; plots.relay.set([]); plots.ident.set([]);
  $('ident-out').textContent = 'Excites the real plant with a pseudo random binary sequence and fits an ARX model by least squares (first half), then validates it on the second half.';
  buildControls();
  resetLive();
  updateSpeedLabel();
  runAnalysis();
}

$('plant').innerHTML = Object.entries(E.PLANTS).map(([k, p]) => `<option value="${k}">${p.name}</option>`).join('');
$('plant').addEventListener('change', e => loadPlant(e.target.value));
$('aw').addEventListener('change', e => { state.cfg.pid.antiWindup = e.target.value; pidChanged(); });
$('integ').addEventListener('change', e => { state.cfg.pid.integrator = e.target.value; pidChanged(); });
$('ts').addEventListener('change', e => { state.cfg.Ts = +e.target.value; state.ident = null; $('use-ident').checked = false; $('use-ident').disabled = true; resetLive(); updateSpeedLabel(); runAnalysis(); });
$('observer').addEventListener('change', () => resetLive());
$('use-ident').addEventListener('change', () => runAnalysis());
$('run').addEventListener('click', () => { state.running = !state.running; $('run').textContent = state.running ? 'Pause' : 'Run'; });
$('reset').addEventListener('click', () => resetLive());
$('dist').addEventListener('click', () => {
  state.distOn = !state.distOn;
  const ui = UI[state.plant];
  state.live.setDisturbance(state.distOn ? ui.dist.on : 0);
  $('dist').textContent = ui.dist.label[state.distOn ? 1 : 0];
});
$('tune').addEventListener('click', runTune);
$('ident').addEventListener('click', runIdent);

loadPlant('motor_speed');
requestAnimationFrame(frame);
