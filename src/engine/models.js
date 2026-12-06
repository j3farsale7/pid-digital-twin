// Discrete-time plant models used inside the control loop.
//  LinearModel: exact zero order hold discretisation of the linear plant
//               (the digital twin), or any discrete state space model such
//               as one produced by system identification.
//  NonlinearPlant: the "real" plant, integrated with fixed step RK4 between
//               samples, including friction and actuator effects.

import { expm, zeros } from './linalg.js';
import { PLANTS, plantParams } from './plants.js';

// Exact ZOH discretisation of x' = A x + B u + E d over one period Ts.
export function zoh(A, B, E, Ts) {
  const n = A.length;
  const M = zeros(n + 2, n + 2);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < n; j++) M[i][j] = A[i][j] * Ts;
    M[i][n] = B[i] * Ts;
    M[i][n + 1] = E[i] * Ts;
  }
  const Phi = expm(M);
  return {
    Ad: Phi.slice(0, n).map(r => r.slice(0, n)),
    Bd: Phi.slice(0, n).map(r => r[n]),
    Ed: Phi.slice(0, n).map(r => r[n + 1]),
  };
}

export class LinearModel {
  // spec: { Ad, Bd, Ed, Cd, y0, nd }
  constructor(spec) {
    this.Ad = spec.Ad;
    this.Bd = spec.Bd;
    this.Ed = spec.Ed || spec.Bd.map(() => 0);
    this.Cd = spec.Cd;
    this.y0 = spec.y0 || 0;
    this.nd = spec.nd || 0;
    this.n = this.Ad.length;
    this.reset();
  }

  static fromPlant(id, params, Ts) {
    const p = plantParams(id, params);
    const lin = PLANTS[id].linear(p);
    const { Ad, Bd, Ed } = zoh(lin.A, lin.B, lin.E, Ts);
    return new LinearModel({ Ad, Bd, Ed, Cd: lin.C, y0: lin.y0, nd: Math.round(lin.delay / Ts) });
  }

  reset() {
    this.x = new Array(this.n).fill(0);
    this.buf = new Array(this.nd).fill(0);
  }

  output() {
    let y = this.y0;
    for (let i = 0; i < this.n; i++) y += this.Cd[i] * this.x[i];
    return y;
  }

  // Advance one sample with input u (before dead time) and disturbance d.
  // With an observer gain L, the innovation (measurement minus prediction)
  // corrects the state as a Kalman predictor.
  step(u, d = 0, innovation = 0, L = null) {
    let ua = u;
    if (this.nd > 0) {
      this.buf.push(u);
      ua = this.buf.shift();
    }
    const x = this.x, nx = new Array(this.n);
    for (let i = 0; i < this.n; i++) {
      let s = this.Bd[i] * ua + this.Ed[i] * d;
      for (let j = 0; j < this.n; j++) s += this.Ad[i][j] * x[j];
      if (L) s += L[i] * innovation;
      nx[i] = s;
    }
    this.x = nx;
  }

  spec() {
    return { Ad: this.Ad, Bd: this.Bd, Ed: this.Ed, Cd: this.Cd, y0: this.y0, nd: this.nd };
  }
}

export class NonlinearPlant {
  constructor(id, params, Ts, substeps = 20) {
    this.id = id;
    this.p = plantParams(id, params);
    const lin = PLANTS[id].linear(this.p);
    this.C = lin.C;
    this.y0 = lin.y0;
    this.n = lin.A.length;
    this.f = PLANTS[id].f(this.p);
    this.Ts = Ts;
    this.substeps = substeps;
    this.nd = Math.round(lin.delay / Ts);
    this.k = [0, 1, 2, 3].map(() => new Array(this.n).fill(0));
    this.tmp = new Array(this.n).fill(0);
    this.reset();
  }

  reset() {
    this.x = new Array(this.n).fill(0);
    this.buf = new Array(this.nd).fill(0);
  }

  // Change physical parameters on the fly (fault injection, load change).
  setParams(over) {
    Object.assign(this.p, over);
    this.f = PLANTS[this.id].f(this.p);
  }

  output() {
    let y = this.y0;
    for (let i = 0; i < this.n; i++) y += this.C[i] * this.x[i];
    return y;
  }

  step(u, d = 0) {
    let ua = u;
    if (this.nd > 0) {
      this.buf.push(u);
      ua = this.buf.shift();
    }
    const n = this.n, h = this.Ts / this.substeps;
    const [k1, k2, k3, k4] = this.k, t = this.tmp;
    let x = this.x.slice();
    for (let s = 0; s < this.substeps; s++) {
      this.f(x, ua, d, k1);
      for (let i = 0; i < n; i++) t[i] = x[i] + 0.5 * h * k1[i];
      this.f(t, ua, d, k2);
      for (let i = 0; i < n; i++) t[i] = x[i] + 0.5 * h * k2[i];
      this.f(t, ua, d, k3);
      for (let i = 0; i < n; i++) t[i] = x[i] + h * k3[i];
      this.f(t, ua, d, k4);
      for (let i = 0; i < n; i++) x[i] += (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
    }
    this.x = x;
  }
}
