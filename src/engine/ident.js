// System identification of a discrete ARX model from a PRBS experiment.
//
//   y_k = -a1 y_{k-1} - ... - a_na y_{k-na}
//         + b1 u_{k-nk} + ... + b_nb u_{k-nk-nb+1} + c + noise
//
// Parameters are the least squares solution (Householder QR). The model is
// converted to observer canonical state space so the twin, the frequency
// analysis and the autotuner can all use the identified model.

import { lstsq } from './linalg.js';
import { Sensor } from './loop.js';
import { NonlinearPlant } from './models.js';
import { steadyInput } from './autotune.js';

// Maximal length PRBS from a 10 bit LFSR (x^10 + x^7 + 1), values +/- 1,
// each bit held for `hold` samples.
export function prbs(n, hold = 1, state = 0x2a5) {
  const out = new Float64Array(n);
  let s = state & 0x3ff || 1;
  let bit = 1;
  for (let k = 0; k < n; k++) {
    if (k % hold === 0) {
      const fb = ((s >> 9) ^ (s >> 6)) & 1;
      s = ((s << 1) | fb) & 0x3ff;
      bit = (s & 1) ? 1 : -1;
    }
    out[k] = bit;
  }
  return out;
}

export function fitARX(u, y, { na, nb, nk }) {
  const start = Math.max(na, nk + nb - 1);
  const phi = [], target = [];
  for (let k = start; k < y.length; k++) {
    const row = [];
    for (let i = 1; i <= na; i++) row.push(-y[k - i]);
    for (let j = 0; j < nb; j++) row.push(u[k - nk - j]);
    row.push(1);
    phi.push(row);
    target.push(y[k]);
  }
  const theta = lstsq(phi, target);
  return { a: theta.slice(0, na), b: theta.slice(na, na + nb), c: theta[na + nb], na, nb, nk };
}

// Free-run simulation of the ARX model (output error, not one step ahead).
export function simulateARX(m, u, yInit) {
  const n = u.length, y = new Float64Array(n);
  const start = Math.max(m.na, m.nk + m.nb - 1);
  for (let k = 0; k < n; k++) {
    if (k < start) { y[k] = yInit[k]; continue; }
    let s = m.c;
    for (let i = 1; i <= m.na; i++) s -= m.a[i - 1] * y[k - i];
    for (let j = 0; j < m.nb; j++) s += m.b[j] * u[k - m.nk - j];
    y[k] = s;
  }
  return y;
}

export function fitPercent(y, yhat, from = 0) {
  let mean = 0, n = 0;
  for (let k = from; k < y.length; k++) { mean += y[k]; n++; }
  mean /= n;
  let num = 0, den = 0;
  for (let k = from; k < y.length; k++) {
    num += (y[k] - yhat[k]) ** 2;
    den += (y[k] - mean) ** 2;
  }
  return 100 * (1 - Math.sqrt(num / den));
}

// Observer canonical form of the ARX transfer function. nk >= 1; the first
// sample of delay is inherent in the strictly proper realisation and the
// rest becomes input dead time.
export function arxToSpec(m) {
  const n = Math.max(m.na, m.nb);
  const a = [...m.a, ...new Array(n - m.na).fill(0)];
  const Ad = Array.from({ length: n }, (_, i) =>
    Array.from({ length: n }, (_, j) => (j === 0 ? -a[i] : j === i + 1 ? 1 : 0)));
  const Bd = Array.from({ length: n }, (_, i) => (i < m.nb ? m.b[i] : 0));
  const Cd = Array.from({ length: n }, (_, i) => (i === 0 ? 1 : 0));
  const sa = 1 + m.a.reduce((s, v) => s + v, 0);
  const y0 = Math.abs(sa) > 1e-6 ? m.c / sa : 0;
  return { Ad, Bd, Ed: new Array(n).fill(0), Cd, y0, nd: m.nk - 1 };
}

// Run a PRBS experiment on the real plant around an operating point, then
// fit on the first half and validate on the second half of the data.
export function identify(cfg, twinSpec, opts = {}) {
  const { na = 2, nb = 2, nk = 1 } = opts;
  const Ts = cfg.Ts;
  const N = opts.N ?? 2000;
  const hold = opts.hold ?? 5;
  const r = opts.r ?? cfg.setpoint[cfg.setpoint.length - 1].v;
  const ss = steadyInput(twinSpec, r);
  const { umin, umax } = cfg.pid;
  const u0 = opts.u0 ?? (isFinite(ss.u0) ? ss.u0 : 0);
  const amp = opts.amp ?? (opts.ampFrac ?? 0.25) * Math.min(umax - u0, u0 - umin);
  const plant = new NonlinearPlant(cfg.plant, cfg.plantParams, Ts, cfg.substeps || 20);
  if (isFinite(ss.u0) && ss.xPerU && plant.x.length === ss.xPerU.length) {
    plant.x = ss.xPerU.map(v => v * u0);
    plant.buf = plant.buf.map(() => u0);
  }
  const sensor = new Sensor(cfg.sensor);
  const seq = prbs(N, hold);
  const u = new Float64Array(N), y = new Float64Array(N);
  for (let k = 0; k < N; k++) {
    u[k] = Math.min(umax, Math.max(umin, u0 + amp * seq[k]));
    y[k] = sensor.measure(plant.output());
    plant.step(u[k], 0);
  }
  const half = Math.floor(N / 2);
  let model;
  try {
    model = fitARX(u.slice(0, half), y.slice(0, half), { na, nb, nk });
  } catch (err) {
    // e.g. the excitation is too small to move the quantised sensor
    return { ok: false, reason: 'data does not excite the model (rank deficient regressor)', u, y, half, u0, amp };
  }
  const yv = y.slice(half), uv = u.slice(half);
  const yhat = simulateARX(model, uv, yv);
  const fit = fitPercent(yv, yhat, Math.max(na, nk + nb - 1));
  return { ok: true, model, spec: arxToSpec(model), u, y, half, yhat, fit, u0, amp };
}
