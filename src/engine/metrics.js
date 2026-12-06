// Step response and control effort metrics.
//
// For a step of the reference from y0 to r1 at time tStep:
//   rise time      10 % to 90 % of the step, linear interpolation between samples
//   overshoot      peak beyond r1 in percent of the step size (0 if none)
//   settling time  time after tStep until y stays inside +/- band of the step
//                  (sample based: first sample after the last excursion)
//   ess            r1 minus the mean of y over the last 10 % of the window
//   IAE, ISE, ITAE rectangle rule integrals of the error after tStep

export function stepMetrics(t, y, u, { tStep, y0, r1, band = 0.02, tEnd = Infinity } = {}) {
  const idx = [];
  for (let k = 0; k < t.length; k++) if (t[k] >= tStep - 1e-12 && t[k] <= tEnd + 1e-12) idx.push(k);
  const span = r1 - y0;
  const dir = span >= 0 ? 1 : -1;
  const Ts = t[1] - t[0];
  const res = {
    riseTime: NaN, overshoot: 0, peak: NaN, peakTime: NaN, settlingTime: NaN,
    ess: NaN, iae: 0, ise: 0, itae: 0, umax: 0, tv: 0,
  };
  if (idx.length < 2 || span === 0) return res;

  const frac = k => (y[k] - y0) / span;
  const crossTime = level => {
    for (let n = 0; n < idx.length; n++) {
      const k = idx[n];
      if (frac(k) >= level) {
        if (n === 0) return t[k];
        const kp = idx[n - 1];
        const f0 = frac(kp), f1 = frac(k);
        return t[kp] + ((level - f0) / (f1 - f0)) * (t[k] - t[kp]);
      }
    }
    return NaN;
  };
  const t10 = crossTime(0.1), t90 = crossTime(0.9);
  res.riseTime = t90 - t10;

  let pk = idx[0];
  for (const k of idx) if (dir * y[k] > dir * y[pk]) pk = k;
  res.peak = y[pk];
  res.peakTime = t[pk] - tStep;
  res.overshoot = Math.max(0, (dir * (y[pk] - r1)) / Math.abs(span)) * 100;

  const tol = band * Math.abs(span);
  let last = -1;
  for (let n = 0; n < idx.length; n++) if (Math.abs(y[idx[n]] - r1) > tol) last = n;
  if (last === -1) res.settlingTime = 0;
  else if (last < idx.length - 1) res.settlingTime = t[idx[last + 1]] - tStep;

  const nTail = Math.max(1, Math.floor(idx.length / 10));
  let tail = 0;
  for (let n = idx.length - nTail; n < idx.length; n++) tail += y[idx[n]];
  res.ess = r1 - tail / nTail;

  for (const k of idx) {
    const e = r1 - y[k];
    res.iae += Math.abs(e) * Ts;
    res.ise += e * e * Ts;
    res.itae += (t[k] - tStep) * Math.abs(e) * Ts;
  }
  if (u) {
    let umaxAbs = 0;
    for (const k of idx) umaxAbs = Math.max(umaxAbs, Math.abs(u[k]));
    for (let n = 1; n < idx.length; n++) res.tv += Math.abs(u[idx[n]] - u[idx[n - 1]]);
    res.umax = umaxAbs;
  }
  return res;
}

// Fraction of samples where the controller output sits on a limit.
export function saturationFraction(u, umin, umax, eps = 1e-9) {
  let n = 0;
  for (const v of u) if (v >= umax - eps || v <= umin + eps) n++;
  return u.length ? n / u.length : 0;
}

// Convenience: metrics for the first setpoint step of a simulation config.
export function metricsForRun(cfg, run, window = null) {
  const sp = cfg.setpoint;
  const step = sp.find((s, i) => i > 0 && s.v !== sp[i - 1].v) || sp[sp.length - 1];
  const prev = sp[sp.indexOf(step) - 1] || { v: 0 };
  const nextChange = cfg.disturbance && cfg.disturbance.length ? Math.min(...cfg.disturbance.map(d => d.t)) : Infinity;
  const tEnd = window ?? Math.min(cfg.T, nextChange - cfg.Ts);
  return stepMetrics(run.t, run.y, run.u, { tStep: step.t, y0: prev.v, r1: step.v, tEnd });
}
