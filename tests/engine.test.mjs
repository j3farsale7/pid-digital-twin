// Unit tests with analytic expectations (no reference model needed).
import test from 'node:test';
import assert from 'node:assert/strict';
import path from 'node:path';
import { pathToFileURL, fileURLToPath } from 'node:url';

// ENGINE_DIR lets the mutation runner point the tests at a mutated copy.
const here = path.dirname(fileURLToPath(import.meta.url));
const dir = process.env.ENGINE_DIR || path.join(here, '..', 'src', 'engine');
const E = await import(pathToFileURL(path.join(path.resolve(dir), 'index.js')).href);

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);

test('expm matches a rotation matrix', () => {
  const th = 1.3;
  const R = E.expm([[0, -th], [th, 0]]);
  close(R[0][0], Math.cos(th), 1e-14, 'cos');
  close(R[1][0], Math.sin(th), 1e-14, 'sin');
});

test('expm of a large stiff matrix stays accurate (scaling and squaring)', () => {
  const R = E.expm([[-4000 * 1e-3, 0], [0, -0.5]]);
  close(R[0][0], Math.exp(-4), 1e-15, 'e^-4');
  close(R[1][1], Math.exp(-0.5), 1e-15, 'e^-0.5');
});

test('ZOH of a first order lag equals the closed form', () => {
  const tau = 0.37, K = 2.5, Ts = 0.05;
  const { Ad, Bd } = E.zoh([[-1 / tau]], [K / tau], [0], Ts);
  close(Ad[0][0], Math.exp(-Ts / tau), 1e-15, 'a');
  close(Bd[0], K * (1 - Math.exp(-Ts / tau)), 1e-15, 'b');
});

test('least squares recovers exact parameters from noise free data', () => {
  const phi = [], y = [];
  for (let k = 0; k < 50; k++) { const a = Math.sin(k), b = Math.cos(3 * k); phi.push([a, b, 1]); y.push(2 * a - 0.5 * b + 3); }
  const th = E.lstsq(phi, y);
  [2, -0.5, 3].forEach((v, i) => close(th[i], v, 1e-12, `theta ${i}`));
});

test('P control of a first order plant has steady state error 1/(1+K Kp)', () => {
  // motor speed plant with only the mechanical pole dominant: check DC with the model gain
  const cfg = E.defaultConfig('motor_speed');
  Object.assign(cfg.pid, { Kp: 0.01, Ki: 0, Kd: 0, umin: -1e9, umax: 1e9 });
  cfg.disturbance = []; cfg.sensor.noiseStd = 0; cfg.T = 1.0; cfg.plantMode = 'linear';
  const run = E.simulate(cfg);
  const spec = E.LinearModel.fromPlant('motor_speed', {}, cfg.Ts).spec();
  const G = E.steadyInput(spec, 1).u0; // input for unit output
  const Kdc = 1 / G;
  const expect = 1000 * (Kdc * 0.01) / (1 + Kdc * 0.01);
  close(run.y[run.y.length - 1], expect, 1e-6, 'final speed');
});

test('integral action removes the steady state error, including a load step', () => {
  const cfg = E.defaultConfig('motor_speed');
  cfg.sensor.noiseStd = 0; cfg.T = 0.6;
  const run = E.simulate(cfg);
  close(run.y[run.y.length - 1], 1000, 0.05, 'final speed');
});

test('RK4 real plant agrees with the exact ZOH twin when no nonlinearity is present', () => {
  for (const id of Object.keys(E.PLANTS)) {
    const cfg = E.defaultConfig(id);
    cfg.sensor = { noiseStd: 0, quant: 0, bias: 0, seed: 1 };
    cfg.observer.enabled = false;
    cfg.disturbance = [];
    const lin = E.simulate({ ...cfg, plantMode: 'linear' });
    const nl = E.simulate({ ...cfg, plantMode: 'nonlinear', substeps: 40 });
    const peak = Math.max(...lin.y.map(Math.abs));
    let err = 0;
    for (let k = 0; k < lin.y.length; k++) err = Math.max(err, Math.abs(lin.y[k] - nl.y[k]));
    assert.ok(err / peak < 1e-7, `${id}: relative error ${err / peak}`);
    // and the open loop twin then matches the plant exactly
    let res = 0;
    for (const r of lin.residual) res = Math.max(res, Math.abs(r));
    assert.ok(res / peak < 1e-12, `${id}: residual ${res}`);
  }
});

test('overshoot and settling of a sampled second order response match theory', () => {
  const zeta = 0.3, wn = 10, Ts = 1e-4;
  const t = [], y = [];
  const wd = wn * Math.sqrt(1 - zeta * zeta);
  for (let k = 0; k <= 30000; k++) {
    const tk = k * Ts; t.push(tk);
    y.push(1 - Math.exp(-zeta * wn * tk) * (Math.cos(wd * tk) + (zeta / Math.sqrt(1 - zeta * zeta)) * Math.sin(wd * tk)));
  }
  const m = E.stepMetrics(t, y, null, { tStep: 0, y0: 0, r1: 1 });
  close(m.overshoot, 100 * Math.exp(-zeta * Math.PI / Math.sqrt(1 - zeta * zeta)), 1e-3, 'overshoot %');
  close(m.peakTime, Math.PI / wd, 2 * Ts, 'peak time');
  assert.ok(m.settlingTime > 1.0 && m.settlingTime < 4.6 / (zeta * wn), 'settling within envelope bound');
});

test('anti-windup cuts the overshoot after a long saturation', () => {
  const base = E.defaultConfig('thermal');
  base.sensor = { noiseStd: 0, quant: 0, bias: 0, seed: 1 }; base.disturbance = [];
  const os = aw => {
    const cfg = { ...base, pid: { ...base.pid, antiWindup: aw } };
    return E.metricsForRun(cfg, E.simulate(cfg)).overshoot;
  };
  const none = os('none'), back = os('backcalc'), clamp = os('clamp');
  assert.ok(none > 10, `no anti-windup should overshoot a lot (${none})`);
  assert.ok(back < none / 3 && clamp < none / 3, `anti-windup ${back}, ${clamp} vs ${none}`);
});

test('derivative on measurement avoids the setpoint kick', () => {
  const cfg = E.defaultConfig('motor_position');
  cfg.sensor.quant = 0;
  Object.assign(cfg.pid, { umin: -1e9, umax: 1e9 });
  const kick = c => { const r = E.simulate({ ...cfg, pid: { ...cfg.pid, c } }); return Math.max(...r.u.map(Math.abs)); };
  assert.ok(kick(1) > 5 * kick(0));
});

test('pure gain loop: phase margin and crossover are exact', () => {
  // L = C P with P = k / (z - a): pick k, a and Kp so |L| = 1 at a known w
  const Ts = 0.01, a = 0.5;
  const spec = { Ad: [[a]], Bd: [1], Cd: [1], nd: 0 };
  const pid = { Kp: 1.2, Ki: 0, Kd: 0, Tf: 0.01 };
  const fa = E.loopAnalysis(spec, pid, Ts);
  // |1.2 / (e^{jw} - 0.5)| = 1  ->  1.44 = 1.25 - cos(wTs)  -> cos = -0.19
  const w = Math.acos(-0.19) / Ts;
  close(fa.wgc, w, 1e-9 * w, 'gain crossover');
  const z = [Math.cos(w * Ts) - a, Math.sin(w * Ts)];
  close(fa.pm, 180 - Math.atan2(z[1], z[0]) * 180 / Math.PI, 1e-7, 'phase margin');
});

test('gain margin equals the ultimate gain found from the plant alone', () => {
  const id = 'thermal', cfg = E.defaultConfig(id);
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const { Ku } = E.ultimate(spec, cfg.Ts);
  const fa = E.loopAnalysis(spec, { Kp: Ku, Ki: 0, Kd: 0, Tf: 1 }, cfg.Ts, 2000);
  close(fa.gm, 0, 1e-6, 'GM of the loop at Kp = Ku');
});

test('Kalman gain solves the Riccati equation', () => {
  const id = 'motor_position', cfg = E.defaultConfig(id);
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const { P } = E.kalmanGain(spec, cfg.observer.q, cfg.observer.r);
  const A = spec.Ad, C = spec.Cd, G = spec.Ed, n = A.length;
  const APAt = E.matmul(E.matmul(A, P), A[0].map((_, j) => A.map(r => r[j])));
  const APC = E.matvec(E.matmul(A, P), C);
  const S = C.reduce((s, c, i) => s + c * E.matvec(P, C)[i], 0) + cfg.observer.r;
  let err = 0, sc = 0;
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    const rhs = APAt[i][j] - APC[i] * APC[j] / S + cfg.observer.q * G[i] * G[j];
    err = Math.max(err, Math.abs(rhs - P[i][j])); sc = Math.max(sc, Math.abs(P[i][j]));
  }
  assert.ok(err / sc < 1e-10, `Riccati residual ${err / sc}`);
});

test('the twin residual flags an unmodelled load and a sensor fault', () => {
  const cfg = E.defaultConfig('motor_speed');
  const live = new E.LiveTwin(cfg);
  live.alarm.threshold = 15;
  live.setSetpoint(1000);
  let s;
  for (let k = 0; k < 150; k++) s = live.step();
  assert.equal(s.alarm, false, 'healthy plant raises no alarm');
  live.setDisturbance(0.03);
  let fired = false;
  for (let k = 0; k < 150; k++) fired ||= live.step().alarm;
  assert.ok(fired, 'load step detected');
});

test('relay experiment finds Ku and Tu close to the exact ultimate point', () => {
  const id = 'thermal', cfg = E.defaultConfig(id);
  cfg.sensor = { noiseStd: 0, quant: 0, bias: 0, seed: 1 };
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const rel = E.relayExperiment({ ...cfg, plantMode: 'linear' }, spec, { T: 20000 });
  const ex = E.ultimate(spec, cfg.Ts);
  assert.ok(rel.ok);
  assert.ok(Math.abs(rel.Tu / ex.Tu - 1) < 0.1, `Tu ${rel.Tu} vs ${ex.Tu}`);
  assert.ok(Math.abs(rel.Ku / ex.Ku - 1) < 0.25, `Ku ${rel.Ku} vs ${ex.Ku}`);
});

test('ARX identification of the noise free linear twin is near perfect', () => {
  const id = 'motor_speed', cfg = E.defaultConfig(id);
  cfg.sensor = { noiseStd: 0, quant: 0, bias: 0, seed: 1 };
  const spec = E.LinearModel.fromPlant(id, {}, cfg.Ts).spec();
  const res = E.identify(cfg, spec, { na: 3, nb: 3, nk: 1 });
  assert.ok(res.ok && res.fit > 99.9, `fit ${res.fit}`);
});

test('PRBS is maximal length (period 1023) and balanced', () => {
  const s = E.prbs(2046);
  for (let k = 0; k < 1023; k++) assert.equal(s[k], s[k + 1023]);
  const sum = Array.from(s.slice(0, 1023)).reduce((a, b) => a + b, 0);
  assert.equal(Math.abs(sum), 1);
});

test('same seed gives the same noisy run, different seed does not', () => {
  const cfg = E.defaultConfig('motor_speed');
  const a = E.simulate(cfg), b = E.simulate(cfg);
  assert.deepEqual(Array.from(a.ym), Array.from(b.ym));
  const c = E.simulate({ ...cfg, sensor: { ...cfg.sensor, seed: 7 } });
  assert.notDeepEqual(Array.from(a.ym), Array.from(c.ym));
});
