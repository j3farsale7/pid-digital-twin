// Physical plant library. Each plant is described by physical parameters,
// a linear state space model (A, B, E, C) used by the twin, and a nonlinear
// right hand side f(x, u, d) used by the "real" plant simulation, which adds
// effects the twin does not model (Coulomb friction, actuator faults).

const RAD_S_TO_RPM = 60 / (2 * Math.PI);
const RAD_TO_DEG = 180 / Math.PI;

export const PLANTS = {
  motor_speed: {
    name: 'DC motor, speed loop',
    output: { label: 'Speed', unit: 'rpm' },
    input: { label: 'Armature voltage', unit: 'V' },
    disturbance: { label: 'Load torque', unit: 'N m' },
    params: {
      R: 2.0,      // armature resistance, ohm
      L: 0.5e-3,   // armature inductance, H
      K: 0.05,     // torque and back-EMF constant, N m/A = V s/rad
      J: 2.0e-5,   // rotor plus load inertia, kg m^2
      b: 1.0e-5,   // viscous friction, N m s/rad
      Tc: 0,       // Coulomb friction torque, N m (real plant only)
      ka: 1,       // actuator gain (1 = healthy driver)
      Tv: 2.0e-3,  // time constant of the encoder speed estimation filter, s
    },
    defaults: {
      Ts: 1e-3, T: 0.3, umin: -12, umax: 12,
      pid: { Kp: 0.02, Ki: 1.0, Kd: 0, Tf: 0.0005 },
      setpoint: [{ t: 0, v: 0 }, { t: 0.01, v: 1000 }],
      disturbance: [{ t: 0.15, v: 0.02 }],
      quant: 0, noiseStd: 2,
      observer: { q: 1e-6, r: 4 },
      alarm: 15,
      range: [0, 2000],
    },
    linear(p) {
      // states: current i, speed w, filtered speed estimate wf
      return {
        A: [[-p.R / p.L, -p.K / p.L, 0], [p.K / p.J, -p.b / p.J, 0], [0, 1 / p.Tv, -1 / p.Tv]],
        B: [1 / p.L, 0, 0],
        E: [0, -1 / p.J, 0],
        C: [0, 0, RAD_S_TO_RPM],
        y0: 0,
        delay: 0,
      };
    },
    f(p) {
      const wc = 1.0; // rad/s smoothing of the friction sign function
      return (x, u, d, out) => {
        const [i, w] = x;
        out[0] = (-p.R * i - p.K * w + p.ka * u) / p.L;
        out[1] = (p.K * i - p.b * w - d - p.Tc * Math.tanh(w / wc)) / p.J;
        out[2] = (w - x[2]) / p.Tv;
      };
    },
  },

  motor_position: {
    name: 'DC motor, position loop',
    output: { label: 'Angle', unit: 'deg' },
    input: { label: 'Armature voltage', unit: 'V' },
    disturbance: { label: 'Load torque', unit: 'N m' },
    params: {
      R: 2.0, L: 0.5e-3, K: 0.05, J: 2.0e-5, b: 1.0e-5, Tc: 0, ka: 1,
    },
    defaults: {
      Ts: 1e-3, T: 0.5, umin: -12, umax: 12,
      pid: { Kp: 0.2, Ki: 0.2, Kd: 0.002, Tf: 0.0005 },
      setpoint: [{ t: 0, v: 0 }, { t: 0.01, v: 90 }],
      disturbance: [{ t: 0.3, v: 0.02 }],
      quant: 360 / 8192, noiseStd: 0,
      observer: { q: 1e-6, r: 1.5e-4 },
      alarm: 0.2,
      range: [-180, 180],
    },
    linear(p) {
      return {
        A: [[-p.R / p.L, -p.K / p.L, 0], [p.K / p.J, -p.b / p.J, 0], [0, 1, 0]],
        B: [1 / p.L, 0, 0],
        E: [0, -1 / p.J, 0],
        C: [0, 0, RAD_TO_DEG],
        y0: 0,
        delay: 0,
      };
    },
    f(p) {
      const wc = 1.0;
      return (x, u, d, out) => {
        const [i, w] = x;
        out[0] = (-p.R * i - p.K * w + p.ka * u) / p.L;
        out[1] = (p.K * i - p.b * w - d - p.Tc * Math.tanh(w / wc)) / p.J;
        out[2] = w;
      };
    },
  },

  thermal: {
    name: 'Room heating (HVAC)',
    output: { label: 'Room temperature', unit: 'degC' },
    input: { label: 'Heater power', unit: 'W' },
    disturbance: { label: 'Heat gain', unit: 'W' },
    params: {
      Ca: 8.0e4,    // air and furniture heat capacity, J/K (heater up to 6 kW)
      Cw: 2.0e6,    // wall heat capacity, J/K
      Raw: 0.004,   // air to wall resistance, K/W
      Rwo: 0.02,    // wall to outdoor resistance, K/W
      Rinf: 0.05,   // infiltration (air to outdoor) resistance, K/W
      Tout: 5,      // outdoor temperature, degC
      delay: 20,    // transport and sensor dead time, s
      ka: 1,        // heater efficiency (1 = healthy)
      Tc: 0,        // unused, kept for a uniform parameter set
    },
    defaults: {
      Ts: 5, T: 5400, umin: 0, umax: 6000,
      pid: { Kp: 1500, Ki: 4.0, Kd: 0, Tf: 20 },
      setpoint: [{ t: 0, v: 5 }, { t: 60, v: 21 }],
      disturbance: [{ t: 2700, v: -1500 }],
      quant: 0.1, noiseStd: 0.02,
      observer: { q: 1e4, r: 0.004 },
      alarm: 0.4,
      range: [0, 30],
    },
    linear(p) {
      return {
        A: [
          [-(1 / p.Raw + 1 / p.Rinf) / p.Ca, 1 / (p.Raw * p.Ca)],
          [1 / (p.Raw * p.Cw), -(1 / p.Raw + 1 / p.Rwo) / p.Cw],
        ],
        B: [1 / p.Ca, 0],
        E: [1 / p.Ca, 0],
        C: [1, 0],
        y0: p.Tout,
        delay: p.delay,
      };
    },
    f(p) {
      return (x, u, d, out) => {
        const [ta, tw] = x;
        out[0] = (p.ka * u + d - (ta - tw) / p.Raw - ta / p.Rinf) / p.Ca;
        out[1] = ((ta - tw) / p.Raw - tw / p.Rwo) / p.Cw;
      };
    },
  },
};

export function plantParams(id, overrides = {}) {
  const def = PLANTS[id];
  if (!def) throw new Error(`unknown plant ${id}`);
  return { ...def.params, ...overrides };
}
