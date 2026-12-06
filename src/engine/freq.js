// Frequency domain analysis of the sampled loop.
//
// Plant:      P(z) = C (zI - Ad)^-1 Bd z^-nd       (exact ZOH model)
// Controller: C(z) = Kp + I(z) + bd (z - 1) / (z - ad)
//   I(z) = Ki Ts / (z - 1)          forward rule
//        = Ki Ts z / (z - 1)        backward rule
//        = Ki Ts (z + 1) / (2 (z - 1))  Tustin
// Loop gain L = C P, evaluated on z = exp(j w Ts) for 0 < w < pi / Ts.
// Margins are found on a log grid and refined by bisection.

import { cx, resolventApply } from './linalg.js';

export function plantResponse(spec, w, Ts) {
  const z = cx.expj(w * Ts);
  const x = resolventApply(z, spec.Ad, spec.Bd);
  let g = [0, 0];
  for (let i = 0; i < x.length; i++) g = cx.add(g, [spec.Cd[i] * x[i][0], spec.Cd[i] * x[i][1]]);
  if (spec.nd) g = cx.mul(g, cx.expj(-w * Ts * spec.nd));
  return g;
}

export function pidResponse(pid, w, Ts) {
  const z = cx.expj(w * Ts);
  const zm1 = [z[0] - 1, z[1]];
  const ad = pid.Tf / (pid.Tf + Ts);
  const bd = pid.Kd / (pid.Tf + Ts);
  let I;
  const kiTs = pid.Ki * Ts;
  if (pid.integrator === 'backward') I = cx.div([kiTs * z[0], kiTs * z[1]], zm1);
  else if (pid.integrator === 'tustin') I = cx.div([0.5 * kiTs * (z[0] + 1), 0.5 * kiTs * z[1]], zm1);
  else I = cx.div([kiTs, 0], zm1);
  const D = cx.div([bd * zm1[0], bd * zm1[1]], [z[0] - ad, z[1]]);
  return cx.add(cx.add([pid.Kp, 0], I), D);
}

export function loopResponse(spec, pid, w, Ts) {
  return cx.mul(pidResponse(pid, w, Ts), plantResponse(spec, w, Ts));
}

export function freqGrid(Ts, n = 600, decades = 4) {
  const wN = Math.PI / Ts;
  const w0 = wN / 10 ** decades;
  const out = new Float64Array(n);
  for (let i = 0; i < n; i++) out[i] = w0 * (wN * 0.999 / w0) ** (i / (n - 1));
  return out;
}

function unwrap(ph) {
  const out = new Float64Array(ph.length);
  out[0] = ph[0];
  for (let i = 1; i < ph.length; i++) {
    let d = ph[i] - ph[i - 1];
    d -= 2 * Math.PI * Math.round(d / (2 * Math.PI));
    out[i] = out[i - 1] + d;
  }
  return out;
}

function bisect(f, a, b, iters = 80) {
  let fa = f(a);
  for (let i = 0; i < iters; i++) {
    const m = 0.5 * (a + b);
    const fm = f(m);
    if ((fm > 0) === (fa > 0)) { a = m; fa = fm; } else b = m;
  }
  return 0.5 * (a + b);
}

// Gain margin, phase margin, crossovers and peak sensitivity of L = H(w).
export function margins(H, grid) {
  const n = grid.length;
  const mag = new Float64Array(n), ph = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const h = H(grid[i]);
    mag[i] = cx.abs(h);
    ph[i] = cx.arg(h);
  }
  const uph = unwrap(ph);
  let pm = Infinity, wgc = NaN, gm = Infinity, wpc = NaN, ms = 0;
  for (let i = 0; i < n; i++) {
    const h = H(grid[i]);
    const s = 1 / cx.abs([1 + h[0], h[1]]);
    if (s > ms) ms = s;
  }
  for (let i = 0; i + 1 < n; i++) {
    // gain crossover: |L| = 1
    const g0 = Math.log(mag[i]), g1 = Math.log(mag[i + 1]);
    if ((g0 > 0) !== (g1 > 0)) {
      const w = bisect(x => Math.log(cx.abs(H(x))), grid[i], grid[i + 1]);
      const a = cx.arg(H(w)) * 180 / Math.PI;
      const m = ((a + 180) % 360 + 360) % 360; // distance above -180, in [0, 360)
      const pmHere = m > 180 ? m - 360 : m;
      if (Math.abs(pmHere) < Math.abs(pm)) { pm = pmHere; wgc = w; }
    }
    // phase crossover: unwrapped phase crosses -180 + 360 k
    const k0 = Math.floor((uph[i] + Math.PI) / (2 * Math.PI));
    const k1 = Math.floor((uph[i + 1] + Math.PI) / (2 * Math.PI));
    if (k0 !== k1) {
      const level = -Math.PI + 2 * Math.PI * Math.max(k0, k1);
      const base = uph[i] - ph[i];
      const w = bisect(x => {
        // continuous phase near this interval: wrap the raw angle next to the grid value
        let a = cx.arg(H(x)) + base;
        a -= 2 * Math.PI * Math.round((a - uph[i]) / (2 * Math.PI));
        return a - level;
      }, grid[i], grid[i + 1]);
      const gmHere = -20 * Math.log10(cx.abs(H(w)));
      if (Math.abs(gmHere) < Math.abs(gm)) { gm = gmHere; wpc = w; }
    }
  }
  return { gm, wpc, pm, wgc, ms, msDb: 20 * Math.log10(ms) };
}

export function loopAnalysis(spec, pid, Ts, n = 600) {
  const grid = freqGrid(Ts, n);
  const H = w => loopResponse(spec, pid, w, Ts);
  const m = margins(H, grid);
  const magDb = new Float64Array(n), phaseDeg = new Float64Array(n);
  const ph = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const h = H(grid[i]);
    magDb[i] = 20 * Math.log10(cx.abs(h));
    ph[i] = cx.arg(h);
  }
  const uph = unwrap(ph);
  // shift so the low frequency phase starts in (-360, 0]
  const shift = -2 * Math.PI * Math.ceil(uph[0] / (2 * Math.PI));
  for (let i = 0; i < n; i++) phaseDeg[i] = (uph[i] + shift) * 180 / Math.PI;
  return { w: grid, magDb, phaseDeg, ...m };
}

// Ultimate gain and period of the plant alone (pure proportional control):
// the phase crossover of the plant with the smallest gain margin.
export function ultimate(spec, Ts, n = 2000) {
  const grid = freqGrid(Ts, n, 5);
  const m = margins(w => plantResponse(spec, w, Ts), grid);
  if (!isFinite(m.wpc)) return { Ku: Infinity, Tu: NaN, w180: NaN };
  const Ku = 1 / cx.abs(plantResponse(spec, m.wpc, Ts));
  return { Ku, Tu: 2 * Math.PI / m.wpc, w180: m.wpc };
}
