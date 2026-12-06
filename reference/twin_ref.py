"""Independent reference model of the digital twin engine.

Written from the written specification in the README, not translated from
the JavaScript. Where the engine has its own numerical routines, this model
uses established library ones instead:

  ZOH discretisation   scipy.signal.cont2discrete   (engine: own Pade expm)
  Kalman gain          scipy.linalg.solve_discrete_are (engine: Riccati iteration)
  Least squares        numpy.linalg.lstsq (SVD)       (engine: Householder QR)
  Frequency response   transfer function polynomials (engine: complex resolvent)
  Crossover search     scipy.optimize.brentq          (engine: bisection)
"""

import math

import numpy as np
from scipy import linalg, optimize, signal

RPM = 60.0 / (2.0 * math.pi)
DEG = 180.0 / math.pi

PLANT_PARAMS = {
    "motor_speed": dict(R=2.0, L=0.5e-3, K=0.05, J=2.0e-5, b=1.0e-5, Tc=0.0, ka=1.0, Tv=2.0e-3),
    "motor_position": dict(R=2.0, L=0.5e-3, K=0.05, J=2.0e-5, b=1.0e-5, Tc=0.0, ka=1.0),
    "thermal": dict(Ca=8.0e4, Cw=2.0e6, Raw=0.004, Rwo=0.02, Rinf=0.05, Tout=5.0, delay=20.0, ka=1.0, Tc=0.0),
}


# ---------------------------------------------------------------- random numbers
class Mulberry32:
    def __init__(self, seed):
        self.a = seed & 0xFFFFFFFF

    def __call__(self):
        self.a = (self.a + 0x6D2B79F5) & 0xFFFFFFFF
        t = self.a
        t = ((t ^ (t >> 15)) * (t | 1)) & 0xFFFFFFFF
        t ^= (t + (((t ^ (t >> 7)) * (t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296.0


def gaussian(rng):
    u1 = 1.0 - rng()
    u2 = rng()
    return math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)


# ---------------------------------------------------------------- plant physics
def params(pid, over=None):
    p = dict(PLANT_PARAMS[pid])
    p.update(over or {})
    return p


def continuous(pid, p):
    """Return A, B (input), E (disturbance), C, output offset, dead time."""
    if pid in ("motor_speed", "motor_position"):
        R, L, K, J, b = p["R"], p["L"], p["K"], p["J"], p["b"]
        elec = [-R / L, -K / L]
        mech = [K / J, -b / J]
        if pid == "motor_speed":
            Tv = p["Tv"]
            A = np.array([elec + [0.0], mech + [0.0], [0.0, 1.0 / Tv, -1.0 / Tv]])
            C = np.array([0.0, 0.0, RPM])
        else:
            A = np.array([elec + [0.0], mech + [0.0], [0.0, 1.0, 0.0]])
            C = np.array([0.0, 0.0, DEG])
        B = np.array([1.0 / L, 0.0, 0.0])
        E = np.array([0.0, -1.0 / J, 0.0])
        return A, B, E, C, 0.0, 0.0
    Ca, Cw, Raw, Rwo, Rinf = p["Ca"], p["Cw"], p["Raw"], p["Rwo"], p["Rinf"]
    gaw, gwo, ginf = 1.0 / Raw, 1.0 / Rwo, 1.0 / Rinf
    A = np.array([[-(gaw + ginf) / Ca, gaw / Ca], [gaw / Cw, -(gaw + gwo) / Cw]])
    B = np.array([1.0 / Ca, 0.0])
    E = np.array([1.0 / Ca, 0.0])
    C = np.array([1.0, 0.0])
    return A, B, E, C, p["Tout"], p["delay"]


def nonlinear_rhs(pid, p):
    if pid in ("motor_speed", "motor_position"):
        R, L, K, J, b, Tc, ka = p["R"], p["L"], p["K"], p["J"], p["b"], p["Tc"], p["ka"]

        def f(x, u, d):
            i, w = x[0], x[1]
            di = (ka * u - R * i - K * w) / L
            dw = (K * i - b * w - d - Tc * math.tanh(w)) / J
            if pid == "motor_speed":
                return [di, dw, (w - x[2]) / p["Tv"]]
            return [di, dw, w]

        return f
    Ca, Cw, Raw, Rwo, Rinf, ka = p["Ca"], p["Cw"], p["Raw"], p["Rwo"], p["Rinf"], p["ka"]

    def f(x, u, d):
        qaw = (x[0] - x[1]) / Raw
        return [(ka * u + d - qaw - x[0] / Rinf) / Ca, (qaw - x[1] / Rwo) / Cw]

    return f


class DiscreteModel:
    """x+ = Ad x + Bd u(k - nd) + Ed d,  y = Cd x + y0."""

    def __init__(self, Ad, Bd, Ed, Cd, y0, nd):
        self.Ad, self.Bd, self.Ed, self.Cd = (np.asarray(v, float) for v in (Ad, Bd, Ed, Cd))
        self.y0, self.nd = float(y0), int(nd)
        self.x = np.zeros(len(self.Bd))
        self.hist = [0.0] * self.nd

    @classmethod
    def from_plant(cls, pid, over, Ts):
        A, B, E, C, y0, delay = continuous(pid, params(pid, over))
        n = len(B)
        Ad, BE, _, _, _ = signal.cont2discrete((A, np.column_stack([B, E]), C.reshape(1, n), np.zeros((1, 2))), Ts, method="zoh")
        return cls(Ad, BE[:, 0], BE[:, 1], C, y0, math.floor(delay / Ts + 0.5))

    def output(self):
        return float(self.Cd @ self.x) + self.y0

    def advance(self, u, d=0.0, innov=0.0, L=None):
        if self.nd:
            self.hist.append(u)
            u = self.hist.pop(0)
        xn = self.Ad @ self.x + self.Bd * u + self.Ed * d
        if L is not None:
            xn = xn + L * innov
        self.x = xn


class RK4Plant:
    def __init__(self, pid, over, Ts, substeps):
        p = params(pid, over)
        _, B, _, C, y0, delay = continuous(pid, p)
        self.f = nonlinear_rhs(pid, p)
        self.C, self.y0 = C, y0
        self.x = [0.0] * len(B)
        self.nd = math.floor(delay / Ts + 0.5)
        self.hist = [0.0] * self.nd
        self.h = Ts / substeps
        self.m = substeps

    def output(self):
        return sum(c * v for c, v in zip(self.C, self.x)) + self.y0

    def advance(self, u, d=0.0, *_):
        if self.nd:
            self.hist.append(u)
            u = self.hist.pop(0)
        x, h, f = self.x, self.h, self.f
        for _ in range(self.m):
            k1 = f(x, u, d)
            k2 = f([a + 0.5 * h * b for a, b in zip(x, k1)], u, d)
            k3 = f([a + 0.5 * h * b for a, b in zip(x, k2)], u, d)
            k4 = f([a + h * b for a, b in zip(x, k3)], u, d)
            x = [a + (h / 6.0) * (p + 2 * q + 2 * r + s) for a, p, q, r, s in zip(x, k1, k2, k3, k4)]
        self.x = x


# ---------------------------------------------------------------- controller
class RefPID:
    def __init__(self, g, Ts):
        self.g = dict(Kp=1.0, Ki=0.0, Kd=0.0, Tf=0.01, b=1.0, c=0.0, umin=-math.inf, umax=math.inf,
                      antiWindup="backcalc", Tt=0.0, integrator="forward")
        self.g.update({k: v for k, v in g.items() if v is not None})
        for k in ("umin", "umax"):
            if isinstance(self.g[k], str):
                self.g[k] = float(self.g[k])
        self.Ts = Ts
        g = self.g
        if g["Tt"] > 0:
            self.Tt = g["Tt"]
        elif g["Ki"] > 0 and g["Kp"] > 0:
            Ti, Td = g["Kp"] / g["Ki"], g["Kd"] / g["Kp"]
            self.Tt = math.sqrt(Ti * Td) if Td > 0 else Ti
        else:
            self.Tt = math.inf
        self.i = self.d = self.e1 = self.u1 = self.v1 = 0.0
        self.ed1 = None

    def __call__(self, r, y):
        g, Ts = self.g, self.Ts
        e = r - y
        ed = g["c"] * r - y
        if self.ed1 is None:
            self.ed1 = ed
        Tf = g["Tf"]
        self.d = (Tf * self.d + g["Kd"] * (ed - self.ed1)) / (Tf + Ts)
        rule = g["integrator"]
        if rule == "backward":
            di = g["Ki"] * Ts * e
        elif rule == "tustin":
            di = g["Ki"] * Ts * (e + self.e1) / 2.0
        else:
            di = g["Ki"] * Ts * self.e1
        p = g["Kp"] * (g["b"] * r - y)
        aw = g["antiWindup"]
        if aw == "backcalc":
            self.i += di + Ts / self.Tt * (self.u1 - self.v1)
        elif aw == "clamp":
            trial = p + self.i + di + self.d
            if not ((trial > g["umax"] and di > 0) or (trial < g["umin"] and di < 0)):
                self.i += di
        else:
            self.i += di
        v = p + self.i + self.d
        u = min(g["umax"], max(g["umin"], v))
        self.e1, self.ed1, self.u1, self.v1 = e, ed, u, v
        return u


def kalman_gain(model, q, r):
    G = model.Ed if np.any(model.Ed != 0) else model.Bd
    A, C = model.Ad, model.Cd.reshape(1, -1)
    Q = q * np.outer(G, G)
    P = linalg.solve_discrete_are(A.T, C.T, Q, np.array([[r]]))
    return (A @ P @ C.T / (C @ P @ C.T + r)).ravel()


def step_at(profile, t):
    val = 0.0
    for seg in profile or []:
        if t + 1e-12 >= seg["t"]:
            val = seg["v"]
    return val


def sensor_fn(s):
    rng = Mulberry32(s.get("seed", 1))
    std, q, bias = s.get("noiseStd", 0.0), s.get("quant", 0.0), s.get("bias", 0.0)

    def measure(y):
        m = y + bias
        if std > 0:
            m += std * gaussian(rng)
        if q > 0:
            m = q * math.floor(m / q + 0.5)
        return m

    return measure


def make_twin(cfg):
    if cfg.get("modelSpec"):
        s = cfg["modelSpec"]
        return DiscreteModel(s["Ad"], s["Bd"], s.get("Ed") or [0.0] * len(s["Bd"]), s["Cd"], s.get("y0", 0.0), s.get("nd", 0))
    return DiscreteModel.from_plant(cfg["plant"], cfg.get("modelParams", {}), cfg["Ts"])


def simulate(cfg):
    Ts = cfg["Ts"]
    n = round(cfg["T"] / Ts) + 1
    if cfg.get("plantMode") == "linear":
        plant = DiscreteModel.from_plant(cfg["plant"], cfg.get("plantParams", {}), Ts)
    else:
        plant = RK4Plant(cfg["plant"], cfg.get("plantParams", {}), Ts, cfg.get("substeps", 20))
    twin = make_twin(cfg)
    ob = cfg.get("observer") or {}
    L = kalman_gain(twin, ob["q"], ob["r"]) if ob.get("enabled") else None
    ctrl = RefPID(cfg["pid"], Ts)
    meas = sensor_fn(cfg.get("sensor", {}))
    out = {k: np.zeros(n) for k in ("t", "r", "d", "y", "ym", "u", "yTwin", "residual")}
    for k in range(n):
        t = k * Ts
        r, d = step_at(cfg["setpoint"], t), step_at(cfg["disturbance"], t)
        y = plant.output()
        ym = meas(y)
        u = ctrl(r, ym)
        yt = twin.output()
        for key, val in (("t", t), ("r", r), ("d", d), ("y", y), ("ym", ym), ("u", u), ("yTwin", yt), ("residual", ym - yt)):
            out[key][k] = val
        plant.advance(u, d)
        twin.advance(u, 0.0, ym - yt, L)
    return out, L


# ---------------------------------------------------------------- metrics
def step_metrics(t, y, u, tStep, y0, r1, band=0.02, tEnd=math.inf):
    t, y = np.asarray(t), np.asarray(y)
    sel = (t >= tStep - 1e-12) & (t <= tEnd + 1e-12)
    tt, yy = t[sel], y[sel]
    uu = np.asarray(u)[sel]
    span = r1 - y0
    dt = t[1] - t[0]
    f = (yy - y0) / span

    def first_cross(level):
        hits = np.nonzero(f >= level)[0]
        if len(hits) == 0:
            return math.nan
        j = hits[0]
        if j == 0:
            return tt[0]
        return float(np.interp(level, [f[j - 1], f[j]], [tt[j - 1], tt[j]]))

    rise = first_cross(0.9) - first_cross(0.1)
    j = int(np.argmax(yy) if span > 0 else np.argmin(yy))
    os_ = max(0.0, (yy[j] - r1) / span) * 100.0
    out = np.nonzero(np.abs(yy - r1) > band * abs(span))[0]
    if len(out) == 0:
        ts = 0.0
    elif out[-1] == len(yy) - 1:
        ts = math.nan
    else:
        ts = tt[out[-1] + 1] - tStep
    ntail = max(1, len(yy) // 10)
    e = r1 - yy
    return dict(
        riseTime=rise, overshoot=os_, peak=float(yy[j]), peakTime=float(tt[j] - tStep), settlingTime=ts,
        ess=float(r1 - yy[-ntail:].mean()), iae=float(np.sum(np.abs(e)) * dt), ise=float(np.sum(e * e) * dt),
        itae=float(np.sum((tt - tStep) * np.abs(e)) * dt), umax=float(np.max(np.abs(uu))),
        tv=float(np.sum(np.abs(np.diff(uu)))),
    )


# ---------------------------------------------------------------- frequency domain
def plant_tf(model):
    num, den = signal.ss2tf(model.Ad, model.Bd.reshape(-1, 1), model.Cd.reshape(1, -1), np.zeros((1, 1)))
    num = np.trim_zeros(num[0], "f")
    den = np.concatenate([den, np.zeros(model.nd)])  # extra z^-nd
    return num, den


def pid_tf(g, Ts):
    Kp, Ki, Kd, Tf = g["Kp"], g["Ki"], g["Kd"], g["Tf"]
    a = Tf / (Tf + Ts)
    bd = Kd / (Tf + Ts)
    rule = g.get("integrator", "forward")
    inum = {"forward": [Ki * Ts], "backward": [Ki * Ts, 0.0], "tustin": [Ki * Ts / 2, Ki * Ts / 2]}[rule]
    # C(z) = Kp + inum/(z-1) + bd (z-1)/(z-a), common denominator (z-1)(z-a)
    den = np.polymul([1.0, -1.0], [1.0, -a])
    num = np.polyadd(np.polyadd(Kp * den, np.polymul(inum, [1.0, -a])), bd * np.polymul([1.0, -1.0], [1.0, -1.0]))
    return num, den


def loop_fn(model, g, Ts):
    pn, pd = plant_tf(model)
    cn, cd = pid_tf(g, Ts)
    num, den = np.polymul(pn, cn), np.polymul(pd, cd)

    def H(w):
        z = np.exp(1j * w * Ts)
        return np.polyval(num, z) / np.polyval(den, z)

    return H


def grid(Ts, n=600, decades=4):
    wN = math.pi / Ts
    w0 = wN / 10 ** decades
    return np.array([w0 * (wN * 0.999 / w0) ** (i / (n - 1)) for i in range(n)])


def margins(H, w):
    h = np.array([H(x) for x in w])
    mag, ph = np.abs(h), np.angle(h)
    uph = np.unwrap(ph)
    ms = float(np.max(1.0 / np.abs(1.0 + h)))
    pm, wgc, gm, wpc = math.inf, math.nan, math.inf, math.nan
    for i in range(len(w) - 1):
        if (mag[i] > 1) != (mag[i + 1] > 1):
            wc = optimize.brentq(lambda x: abs(H(x)) - 1.0, w[i], w[i + 1], xtol=1e-14, rtol=1e-15)
            m = (math.degrees(np.angle(H(wc))) + 180.0) % 360.0
            here = m - 360.0 if m > 180.0 else m
            if abs(here) < abs(pm):
                pm, wgc = here, wc
        k0 = math.floor((uph[i] + math.pi) / (2 * math.pi))
        k1 = math.floor((uph[i + 1] + math.pi) / (2 * math.pi))
        if k0 != k1:
            level = -math.pi + 2 * math.pi * max(k0, k1)

            def phase(x, i=i):
                a = np.angle(H(x))
                return a + 2 * math.pi * round((uph[i] - a) / (2 * math.pi)) - level

            wc = optimize.brentq(phase, w[i], w[i + 1], xtol=1e-14, rtol=1e-15)
            here = -20.0 * math.log10(abs(H(wc)))
            if abs(here) < abs(gm):
                gm, wpc = here, wc
    return dict(gm=gm, wpc=wpc, pm=pm, wgc=wgc, ms=ms)


# ---------------------------------------------------------------- relay autotune
def relay_analysis(t, y, r, h, eps):
    t, e = np.asarray(t), np.asarray(y) - r
    idx = np.nonzero((e[:-1] < 0) & (e[1:] >= 0))[0]
    ups = [t[k] + (-e[k] / (e[k + 1] - e[k])) * (t[k + 1] - t[k]) for k in idx]
    if len(ups) < 5:
        return dict(ok=False)
    Tu = (ups[-1] - ups[-4]) / 3.0
    seg = np.asarray(y)[t >= ups[-3]]
    a = (seg.max() - seg.min()) / 2.0
    if a < 1.5 * eps:
        return dict(ok=False)
    Ku = 4 * h / (math.pi * math.sqrt(max(a * a - eps * eps, 1e-30)))
    return dict(ok=True, Ku=Ku, Tu=Tu, a=a)


# ---------------------------------------------------------------- identification
def prbs(n, hold=1, state=0x2A5):
    s = (state & 0x3FF) or 1
    out, bit = [], 1
    for k in range(n):
        if k % hold == 0:
            fb = ((s >> 9) ^ (s >> 6)) & 1
            s = ((s << 1) | fb) & 0x3FF
            bit = 1 if s & 1 else -1
        out.append(float(bit))
    return np.array(out)


def fit_arx(u, y, na, nb, nk):
    start = max(na, nk + nb - 1)
    rows = [[-y[k - i] for i in range(1, na + 1)] + [u[k - nk - j] for j in range(nb)] + [1.0]
            for k in range(start, len(y))]
    theta, *_ = np.linalg.lstsq(np.array(rows), np.array(y[start:]), rcond=None)
    return theta
