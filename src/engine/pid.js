// Discrete PID controller as it would run on a microcontroller.
//
//   P = Kp (b r - y)                      setpoint weighting on P
//   D = filtered backward difference of Kd (c r - y), time constant Tf
//   I = Ki times the integral of e = r - y, by forward, backward or Tustin rule
//   u = sat(P + I + D)
//
// Anti-windup: 'none', 'clamp' (conditional integration) or 'backcalc'
// (back-calculation with tracking time Tt).

export const PID_DEFAULTS = {
  Kp: 1, Ki: 0, Kd: 0, Tf: 0.01, b: 1, c: 0,
  umin: -Infinity, umax: Infinity,
  antiWindup: 'backcalc', Tt: 0, integrator: 'forward',
};

export class PID {
  constructor(params, Ts) {
    this.Ts = Ts;
    this.set(params);
    this.reset();
  }

  set(params) {
    this.p = { ...PID_DEFAULTS, ...(this.p || {}), ...params };
    const p = this.p;
    this.ad = p.Tf / (p.Tf + this.Ts);
    this.bd = p.Kd / (p.Tf + this.Ts);
    // Default tracking time: sqrt(Ti Td) if derivative is used, else Ti.
    if (p.Tt > 0) this.Tt = p.Tt;
    else if (p.Ki > 0 && p.Kp > 0) {
      const Ti = p.Kp / p.Ki, Td = p.Kd / p.Kp;
      this.Tt = Td > 0 ? Math.sqrt(Ti * Td) : Ti;
    } else this.Tt = Infinity;
  }

  reset() {
    this.I = 0;
    this.D = 0;
    this.ePrev = 0;
    this.edPrev = null;
    this.uPrev = 0;
    this.vPrev = 0;
  }

  step(r, y) {
    const p = this.p, Ts = this.Ts;
    const e = r - y;
    const P = p.Kp * (p.b * r - y);
    const ed = p.c * r - y;
    if (this.edPrev === null) this.edPrev = ed;
    this.D = this.ad * this.D + this.bd * (ed - this.edPrev);

    let inc;
    if (p.integrator === 'backward') inc = p.Ki * Ts * e;
    else if (p.integrator === 'tustin') inc = p.Ki * Ts * 0.5 * (e + this.ePrev);
    else inc = p.Ki * Ts * this.ePrev;

    if (p.antiWindup === 'backcalc') {
      inc += (Ts / this.Tt) * (this.uPrev - this.vPrev);
      this.I += inc;
    } else if (p.antiWindup === 'clamp') {
      const vTry = P + this.I + inc + this.D;
      const pushesUp = vTry > p.umax && inc > 0;
      const pushesDown = vTry < p.umin && inc < 0;
      if (!pushesUp && !pushesDown) this.I += inc;
    } else {
      this.I += inc;
    }

    const v = P + this.I + this.D;
    const u = Math.min(p.umax, Math.max(p.umin, v));
    this.ePrev = e;
    this.edPrev = ed;
    this.uPrev = u;
    this.vPrev = v;
    this.last = { P, I: this.I, D: this.D, v, u };
    return u;
  }
}
