// Closed loop simulation: digital PID + real plant + digital twin shadow.
//
// At every sample k (t = k Ts):
//   1. the sensor measures the real plant output (bias, noise, quantisation)
//   2. the PID computes u_k from r_k and the measurement
//   3. u_k is held for one period (ZOH) and applied to the real plant
//   4. the twin model receives the same u_k (but not the unknown disturbance)
//      and the residual (measurement minus twin prediction) is logged.

import { PLANTS } from './plants.js';
import { LinearModel, NonlinearPlant } from './models.js';
import { PID } from './pid.js';
import { mulberry32, gaussian } from './rng.js';
import { kalmanGain } from './observer.js';

export function profileAt(profile, t, eps = 1e-12) {
  let v = 0;
  for (const seg of profile || []) if (t + eps >= seg.t) v = seg.v;
  return v;
}

export function defaultConfig(id) {
  const d = PLANTS[id].defaults;
  return {
    plant: id,
    plantParams: {},
    modelParams: {},
    Ts: d.Ts,
    T: d.T,
    pid: { ...d.pid, umin: d.umin, umax: d.umax, b: 1, c: 0, antiWindup: 'backcalc', integrator: 'forward' },
    setpoint: d.setpoint.map(s => ({ ...s })),
    disturbance: d.disturbance.map(s => ({ ...s })),
    sensor: { noiseStd: d.noiseStd, quant: d.quant, bias: 0, seed: 1 },
    substeps: 20,
    plantMode: 'nonlinear',
    observer: { enabled: true, ...d.observer },
  };
}

export class Sensor {
  constructor({ noiseStd = 0, quant = 0, bias = 0, seed = 1 } = {}) {
    this.noiseStd = noiseStd;
    this.quant = quant;
    this.bias = bias;
    this.rand = mulberry32(seed);
  }

  measure(y) {
    let m = y + this.bias;
    if (this.noiseStd > 0) m += this.noiseStd * gaussian(this.rand);
    if (this.quant > 0) m = this.quant * Math.floor(m / this.quant + 0.5);
    return m;
  }
}

export function makePlant(cfg) {
  if (cfg.plantMode === 'linear') {
    if (cfg.modelSpec && cfg.useModelAsPlant) return new LinearModel(cfg.modelSpec);
    return LinearModel.fromPlant(cfg.plant, cfg.plantParams, cfg.Ts);
  }
  return new NonlinearPlant(cfg.plant, cfg.plantParams, cfg.Ts, cfg.substeps || 20);
}

export function makeTwin(cfg) {
  if (cfg.modelSpec) return new LinearModel(cfg.modelSpec);
  return LinearModel.fromPlant(cfg.plant, cfg.modelParams || {}, cfg.Ts);
}

export function twinGain(cfg, twin) {
  const ob = cfg.observer;
  if (!ob || !ob.enabled) return null;
  return kalmanGain(twin.spec(), ob.q, ob.r).L;
}

export function simulate(cfg) {
  const Ts = cfg.Ts;
  const N = Math.round(cfg.T / Ts) + 1;
  const plant = makePlant(cfg);
  const twin = makeTwin(cfg);
  const pid = new PID(cfg.pid, Ts);
  const sensor = new Sensor(cfg.sensor);
  const L = twinGain(cfg, twin);
  const out = {
    t: new Float64Array(N), r: new Float64Array(N), d: new Float64Array(N),
    y: new Float64Array(N), ym: new Float64Array(N), u: new Float64Array(N),
    yTwin: new Float64Array(N), residual: new Float64Array(N),
  };
  for (let k = 0; k < N; k++) {
    const t = k * Ts;
    const r = profileAt(cfg.setpoint, t);
    const d = profileAt(cfg.disturbance, t);
    const y = plant.output();
    const ym = sensor.measure(y);
    const u = pid.step(r, ym);
    const yt = twin.output();
    out.t[k] = t; out.r[k] = r; out.d[k] = d;
    out.y[k] = y; out.ym[k] = ym; out.u[k] = u;
    out.yTwin[k] = yt; out.residual[k] = ym - yt;
    plant.step(u, d);
    twin.step(u, 0, ym - yt, L);
  }
  return out;
}

// Interactive real-time twin used by the web page: same loop as simulate(),
// advanced a few samples per animation frame, with on-the-fly changes.
export class LiveTwin {
  constructor(cfg) {
    this.configure(cfg);
  }

  configure(cfg) {
    this.cfg = cfg;
    this.plant = new NonlinearPlant(cfg.plant, cfg.plantParams, cfg.Ts, cfg.substeps || 20);
    this.twin = makeTwin(cfg);
    this.pid = new PID(cfg.pid, cfg.Ts);
    this.sensor = new Sensor(cfg.sensor);
    this.L = twinGain(cfg, this.twin);
    this.k = 0;
    this.r = profileAt(cfg.setpoint, 0);
    this.d = 0;
    this.alarm = { threshold: Infinity, filtered: 0, alpha: 0.05, active: false };
  }

  setSetpoint(r) { this.r = r; }
  setDisturbance(d) { this.d = d; }
  setPid(p) { this.pid.set(p); }
  setPlantParams(p) { this.plant.setParams(p); }

  step() {
    const Ts = this.cfg.Ts;
    const t = this.k * Ts;
    const y = this.plant.output();
    const ym = this.sensor.measure(y);
    const u = this.pid.step(this.r, ym);
    const yt = this.twin.output();
    const res = ym - yt;
    const a = this.alarm;
    a.filtered += a.alpha * (res - a.filtered);
    a.active = Math.abs(a.filtered) > a.threshold;
    this.plant.step(u, this.d);
    this.twin.step(u, 0, res, this.L);
    this.k++;
    return { t, r: this.r, d: this.d, y, ym, u, yTwin: yt, residual: res, resFilt: a.filtered, alarm: a.active, x: this.plant.x };
  }
}
