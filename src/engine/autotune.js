// Relay feedback autotuning (Astrom and Hagglund).
//
// The PID is replaced by a relay with hysteresis eps around a bias u0:
//   u = u0 + h  if e >  eps,   u = u0 - h  if e < -eps,   unchanged otherwise.
// The loop settles into a limit cycle whose period approximates the ultimate
// period Tu, and the describing function of the relay gives the ultimate gain
//   Ku = 4 h / (pi sqrt(a^2 - eps^2)),  a = oscillation amplitude.

import { solve, eye, add } from './linalg.js';
import { makePlant, Sensor, profileAt } from './loop.js';

export const TUNING_RULES = {
  zn: { name: 'Ziegler-Nichols', kp: 0.6, ti: 0.5, td: 0.125 },
  someOvershoot: { name: 'ZN some overshoot', kp: 0.33, ti: 0.5, td: 1 / 3 },
  noOvershoot: { name: 'ZN no overshoot', kp: 0.2, ti: 0.5, td: 1 / 3 },
  tyreusLuyben: { name: 'Tyreus-Luyben', kp: 1 / 2.2, ti: 2.2, td: 1 / 6.3 },
};

export function gainsFromUltimate(Ku, Tu, rule, Ts) {
  const r = TUNING_RULES[rule];
  const Kp = r.kp * Ku, Ti = r.ti * Tu, Td = r.td * Tu;
  return { Kp, Ki: Kp / Ti, Kd: Kp * Td, Tf: Math.max(Td / 10, 2 * Ts) };
}

// Steady-state input that holds the linear model output at r (NaN if the
// model integrates, e.g. a position loop).
export function steadyInput(spec, r) {
  const n = spec.Ad.length;
  try {
    const IA = add(eye(n), spec.Ad, -1);
    const x = solve(IA, spec.Bd.map(v => [v]));
    const g = spec.Cd.reduce((s, c, i) => s + c * x[i][0], 0);
    if (!isFinite(g) || Math.abs(g) < 1e-12 || Math.abs(g) > 1e9) return { u0: NaN, xPerU: null };
    return { u0: (r - spec.y0) / g, xPerU: x.map(row => row[0]) };
  } catch {
    return { u0: NaN, xPerU: null };
  }
}

export function relayExperiment(cfg, twinSpec, opts = {}) {
  const Ts = cfg.Ts;
  const { umin, umax } = cfg.pid;
  const r = opts.r ?? profileAt(cfg.setpoint, cfg.T);
  const ss = steadyInput(twinSpec, r);
  const integrating = !isFinite(ss.u0);
  const u0 = opts.u0 ?? (integrating ? 0.5 * (umin + umax) : ss.u0);
  const room = Math.min(umax - u0, u0 - umin);
  const h = opts.h ?? (opts.hFrac ?? 0.5) * room;
  const eps = opts.eps ?? 0;
  const T = opts.T ?? cfg.T * 2;
  const plant = makePlant({ ...cfg, plantMode: opts.plantMode ?? cfg.plantMode });
  // start at the operating point when the model has one
  if (!integrating && ss.xPerU) {
    if (plant.x.length === ss.xPerU.length) plant.x = ss.xPerU.map(v => v * u0);
    if (plant.buf) plant.buf = plant.buf.map(() => u0);
  } else if (integrating && opts.r === undefined) {
    // integrating plant: oscillate around its starting output
  }
  const rr = integrating && opts.r === undefined ? plant.output() : r;
  const sensor = new Sensor(cfg.sensor);
  const N = Math.round(T / Ts) + 1;
  const t = new Float64Array(N), y = new Float64Array(N), u = new Float64Array(N);
  let uk = u0 + h;
  for (let k = 0; k < N; k++) {
    const ym = sensor.measure(plant.output());
    const e = rr - ym;
    if (e > eps) uk = u0 + h;
    else if (e < -eps) uk = u0 - h;
    t[k] = k * Ts; y[k] = ym; u[k] = uk;
    plant.step(uk, 0);
  }
  const res = analyseRelay(t, y, rr, h, eps);
  return { ...res, t, y, u, r: rr, u0, h, eps };
}

export function analyseRelay(t, y, r, h, eps) {
  const ups = [];
  for (let k = 1; k < y.length; k++) {
    const e0 = y[k - 1] - r, e1 = y[k] - r;
    if (e0 < 0 && e1 >= 0) ups.push(t[k - 1] + (-e0 / (e1 - e0)) * (t[k] - t[k - 1]));
  }
  if (ups.length < 5) return { ok: false, Ku: NaN, Tu: NaN, a: NaN, cycles: ups.length };
  const last = ups.slice(-4);
  const Tu = (last[3] - last[0]) / 3;
  const tFrom = last[1];
  let ymax = -Infinity, ymin = Infinity;
  for (let k = 0; k < y.length; k++) {
    if (t[k] >= tFrom) { ymax = Math.max(ymax, y[k]); ymin = Math.min(ymin, y[k]); }
  }
  const a = 0.5 * (ymax - ymin);
  if (a < 1.5 * eps) return { ok: false, Ku: NaN, Tu, a, cycles: ups.length, reason: 'Oscillation is too small compared with the relay hysteresis.' };
  const Ku = 4 * h / (Math.PI * Math.sqrt(Math.max(a * a - eps * eps, 1e-30)));
  return { ok: true, Ku, Tu, a, cycles: ups.length };
}
