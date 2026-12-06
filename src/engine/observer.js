// Steady-state Kalman predictor gain for the twin model, so that the twin
// tracks the real plant through measurements instead of drifting open loop.
//
//   x_{k+1} = Ad x_k + Bd u_k + L (y_k - C x_k - y0)
//
// P solves the discrete algebraic Riccati equation
//   P = Ad P Ad' - Ad P C' (C P C' + r)^-1 C P Ad' + q G G'
// with process noise entering through G (the disturbance channel when the
// model has one, otherwise the input channel). Solved with the structure
// preserving doubling algorithm, which converges quadratically.

import { add, eye, matmul, solve } from './linalg.js';

const T = M => M[0].map((_, j) => M.map(r => r[j]));

export function kalmanGain(spec, q, r, { tol = 1e-14, maxIter = 100 } = {}) {
  const { Ad, Cd } = spec;
  const n = Ad.length;
  const hasE = spec.Ed && spec.Ed.some(v => v !== 0);
  const G = hasE ? spec.Ed : spec.Bd;
  // Filter DARE = control DARE with A -> Ad', B -> Cd'.
  let A = T(Ad);
  let Gm = Cd.map(ci => Cd.map(cj => (ci * cj) / r));
  let H = G.map(gi => G.map(gj => q * gi * gj));
  let iters = 0;
  for (; iters < maxIter; iters++) {
    const W = add(eye(n), matmul(Gm, H));
    const WiA = solve(W, A);          // W^-1 A
    const WiG = solve(W, Gm);         // W^-1 G
    const At = T(A);
    const An = matmul(A, WiA);
    const Gn = add(Gm, matmul(matmul(A, WiG), At));
    const Hn = add(H, matmul(matmul(At, H), WiA));
    let diff = 0, scale = 0;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
      diff = Math.max(diff, Math.abs(Hn[i][j] - H[i][j]));
      scale = Math.max(scale, Math.abs(Hn[i][j]));
    }
    A = An; Gm = Gn; H = Hn;
    if (diff <= tol * scale) break;
  }
  const P = H.map((row, i) => row.map((v, j) => 0.5 * (v + H[j][i])));
  const PC = P.map(row => row.reduce((s, v, j) => s + v * Cd[j], 0));
  const S = Cd.reduce((s, c, i) => s + c * PC[i], 0) + r;
  const L = Ad.map(row => row.reduce((s, a, k) => s + a * PC[k], 0) / S);
  return { L, P, iters };
}
