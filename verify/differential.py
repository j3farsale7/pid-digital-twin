"""Random differential testing: JavaScript engine against the Python reference.

Generates random plants, controllers, sensors and scenarios, runs both models
and compares every trace sample, metric, margin, observer gain, relay result
and identified model. Prints a results table and exits non zero on any
mismatch.

Usage: python verify/differential.py [--cases N] [--seed S] [--engine DIR] [--json OUT]
"""

import argparse
import warnings
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "reference"))
import twin_ref as ref  # noqa: E402

DEFAULTS = {
    "motor_speed": dict(Ts=1e-3, T=0.3, umin=-12, umax=12, pid=dict(Kp=0.02, Ki=1.0, Kd=0.0, Tf=0.0005),
                        sp=1000, dist=0.02, quant=0.0, noise=2.0, q=1e-6, r=4.0),
    "motor_position": dict(Ts=1e-3, T=0.5, umin=-12, umax=12, pid=dict(Kp=0.2, Ki=0.2, Kd=0.002, Tf=0.0005),
                           sp=90, dist=0.02, quant=360 / 8192, noise=0.0, q=1e-6, r=1.5e-4),
    "thermal": dict(Ts=5.0, T=5400, umin=0, umax=6000, pid=dict(Kp=1500, Ki=4.0, Kd=0.0, Tf=20),
                    sp=21, dist=-1500, quant=0.1, noise=0.02, q=1e4, r=0.004),
}

TOL_TRACE = 1e-7    # relative to the trace's peak magnitude (high gain loops amplify rounding)
TOL_METRIC = 1e-7
TOL_FREQ = 1e-5  # polynomial form of stiff plants is less well conditioned
TOL_GAIN = 1e-6
TOL_ARX = 1e-6


def logu(rng, lo, hi):
    return math.exp(rng.uniform(math.log(lo), math.log(hi)))


def random_case(rng, idx):
    pid_name = rng.choice(list(DEFAULTS))
    d = DEFAULTS[pid_name]
    base = ref.PLANT_PARAMS[pid_name]
    scal = [k for k in base if k not in ("Tc", "ka", "Tout", "delay")]
    plant_over = {k: base[k] * logu(rng, 0.5, 2.0) for k in scal if rng.random() < 0.7}
    model_over = {k: base[k] * logu(rng, 0.8, 1.25) for k in scal if rng.random() < 0.3}
    if pid_name == "thermal":
        plant_over["Tout"] = rng.uniform(-10, 15)
        model_over["Tout"] = plant_over["Tout"]
        dl = rng.choice([0.0, 5.0, 10.0, 20.0, 40.0])
        plant_over["delay"] = dl
        model_over["delay"] = dl
    nonlinear = rng.random() < 0.5
    if nonlinear:
        if pid_name != "thermal" and rng.random() < 0.6:
            plant_over["Tc"] = logu(rng, 1e-4, 5e-3)
        if rng.random() < 0.3:
            plant_over["ka"] = rng.uniform(0.6, 1.0)
    Ts = d["Ts"] * rng.choice([0.5, 1.0, 2.0])
    T = d["T"] * rng.uniform(0.4, 1.0)
    g = {k: v * logu(rng, 0.25, 4.0) for k, v in d["pid"].items()}
    if rng.random() < 0.3:
        g["Kd"] = 0.0
    if rng.random() < 0.1:
        g["Ki"] = 0.0
    if g["Kd"] == 0 and rng.random() < 0.5:
        g["Kd"] = d["pid"]["Kp"] * d["Ts"] * logu(rng, 0.5, 20)
    span = d["umax"] - d["umin"]
    g.update(
        b=rng.choice([1.0, 0.0, rng.uniform(0, 1)]),
        c=rng.choice([0.0, 1.0, rng.uniform(0, 1)]),
        umin=d["umin"] - (0 if d["umin"] == 0 else rng.uniform(0, 0.3) * span),
        umax=d["umax"] * rng.uniform(0.5, 1.5),
        antiWindup=rng.choice(["none", "clamp", "backcalc"]),
        integrator=rng.choice(["forward", "backward", "tustin"]),
        Tt=rng.choice([0.0, logu(rng, 0.2, 5) * (g["Kp"] / g["Ki"] if g["Ki"] > 0 else 1.0)]),
    )
    y0 = 0.0 if pid_name != "thermal" else plant_over["Tout"]
    t1 = rng.uniform(0.0, 0.1) * T
    r1 = y0 + d["sp"] * rng.uniform(0.3, 1.5) * (1 if pid_name == "thermal" else rng.choice([1, -1])) + (0 if pid_name != "thermal" else 16 - d["sp"])
    setpoint = [{"t": 0.0, "v": y0}, {"t": t1, "v": r1}]
    if rng.random() < 0.4:
        setpoint.append({"t": rng.uniform(0.6, 0.9) * T, "v": y0 + (r1 - y0) * rng.uniform(0.2, 1.2)})
    dist = [{"t": rng.uniform(0.4, 0.8) * T, "v": d["dist"] * rng.uniform(-1.5, 1.5)}] if rng.random() < 0.7 else []
    sensor = dict(noiseStd=d["noise"] * rng.choice([0, 0.5, 1, 3]), quant=d["quant"] * rng.choice([0, 1, 4]) if d["quant"] else rng.choice([0, 0, 1.0]),
                  bias=rng.choice([0.0, 0.0, 0.01 * d["sp"]]), seed=rng.randrange(1, 2**31))
    observer = dict(enabled=rng.random() < 0.6, q=d["q"] * logu(rng, 0.01, 100), r=d["r"] * logu(rng, 0.1, 10))
    cfg = dict(plant=pid_name, plantParams=plant_over, modelParams=model_over, Ts=Ts, T=T, pid=g,
               setpoint=setpoint, disturbance=dist, sensor=sensor, substeps=rng.choice([5, 10, 20]),
               plantMode="nonlinear" if nonlinear else "linear", observer=observer)
    case = dict(id=idx, cfg=cfg, metrics=dict(tStep=t1, y0=y0, r1=r1, tEnd=(dist[0]["t"] - Ts) if dist else T))
    if rng.random() < 0.5:
        case["relay"] = dict(T=T * 2, eps=rng.choice([0.0, 0.002 * abs(r1 - y0)]))
    if rng.random() < 0.5:
        case["arx"] = dict(na=rng.choice([1, 2, 3]), nb=rng.choice([1, 2]), nk=rng.choice([1, 2, 3]), hold=rng.choice([1, 3, 7]))
    return case


def as_float(v):
    if isinstance(v, str):
        return float(v.replace("Infinity", "inf"))
    return float(v)


def rel_err(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    both_nan = np.isnan(a) & np.isnan(b)
    same_inf = np.isinf(a) & np.isinf(b) & (np.sign(a) == np.sign(b))
    ok = both_nan | same_inf
    if np.any((np.isnan(a) | np.isnan(b) | np.isinf(a) | np.isinf(b)) & ~ok):
        return math.inf
    a, b = np.where(ok, 0, a), np.where(ok, 0, b)
    scale = max(1.0, float(np.max(np.abs(b)))) if b.size else 1.0
    return float(np.max(np.abs(a - b))) / scale if a.size else 0.0


def relay_ref(case, cfg, twin_model):
    """Reference relay experiment on the linear twin (written independently)."""
    Ts = cfg["Ts"]
    g = cfg["pid"]
    r = case["cfg"]["setpoint"][-1]["v"] if False else ref.step_at(cfg["setpoint"], cfg["T"])
    M = twin_model
    n = len(M.Bd)
    plant = ref.DiscreteModel.from_plant(cfg["plant"], cfg.get("plantParams", {}), Ts)
    try:
        xpu = np.linalg.solve(np.eye(n) - M.Ad, M.Bd)
        gain = float(M.Cd @ xpu)
        integrating = not (np.isfinite(gain) and 1e-12 < abs(gain) < 1e9)
    except np.linalg.LinAlgError:
        integrating = True
    u0 = 0.5 * (g["umin"] + g["umax"]) if integrating else (r - M.y0) / gain
    h = 0.5 * min(g["umax"] - u0, u0 - g["umin"])
    eps = case["relay"]["eps"]
    if not integrating:
        plant.x = xpu * u0
        plant.hist = [u0] * plant.nd
    else:
        r = plant.output()
    meas = ref.sensor_fn(cfg.get("sensor", {}))
    N = round(case["relay"]["T"] / Ts) + 1
    t, y = np.arange(N) * Ts, np.zeros(N)
    u = u0 + h
    for k in range(N):
        ym = meas(plant.output())
        e = r - ym
        if e > eps:
            u = u0 + h
        elif e < -eps:
            u = u0 - h
        y[k] = ym
        plant.advance(u, 0.0)
    res = ref.relay_analysis(t, y, r, h, eps)
    res["y"] = y
    return res


def arx_ref(case, cfg, M, jsa):
    """Reference PRBS experiment on the RK4 plant, then least squares fit."""
    a = case["arx"]
    Ts, g = cfg["Ts"], cfg["pid"]
    n, N = len(M.Bd), 600
    r = cfg["setpoint"][-1]["v"]
    plant = ref.RK4Plant(cfg["plant"], cfg.get("plantParams", {}), Ts, cfg.get("substeps", 20))
    xpu = None
    try:
        xpu = np.linalg.solve(np.eye(n) - M.Ad, M.Bd)
        gain = float(M.Cd @ xpu)
        u0 = (r - M.y0) / gain if (np.isfinite(gain) and 1e-12 < abs(gain) < 1e9) else math.nan
    except np.linalg.LinAlgError:
        u0 = math.nan
    if math.isfinite(u0):
        plant.x = list(xpu * u0)
        plant.hist = [u0] * plant.nd
    else:
        u0 = 0.0
    amp = 0.25 * min(g["umax"] - u0, u0 - g["umin"])
    meas = ref.sensor_fn(cfg.get("sensor", {}))
    seq = ref.prbs(N, a["hold"])
    u, y = np.zeros(N), np.zeros(N)
    for k in range(N):
        u[k] = min(g["umax"], max(g["umin"], u0 + amp * seq[k]))
        y[k] = meas(plant.output())
        plant.advance(u[k], 0.0)
    half = N // 2
    data_err = max(rel_err(jsa["u"], u), rel_err(jsa["y"], y))
    start = max(a["na"], a["nk"] + a["nb"] - 1)
    rows = [[-y[k - i] for i in range(1, a["na"] + 1)] + [u[k - a["nk"] - j] for j in range(a["nb"])] + [1.0]
            for k in range(start, half)]
    Phi = np.array(rows)
    Rdiag = np.abs(np.diag(np.linalg.qr(Phi, mode="r")))
    ratio = float(Rdiag.min() / np.linalg.norm(Phi, axis=0).max())
    full_rank = ratio > 1e-10  # same documented criterion as the engine
    ambiguous = 1e-11 < ratio < 1e-9
    if not full_rank or not jsa["ok"]:
        # both sides must agree that the experiment cannot identify the model
        agree = full_rank == jsa["ok"] or ambiguous
        return {"arx_data": data_err, "arx": 0.0 if agree else math.inf}
    th = ref.fit_arx(u[:half], y[:half], a["na"], a["nb"], a["nk"])
    scale = max(1.0, float(np.max(np.abs(th))))
    return {"arx_data": data_err,
            "arx": float(np.max(np.abs(np.array(jsa["theta"]) - th))) / scale}


def compare(case, js):
    cfg = case["cfg"]
    rec = {}
    out, L = ref.simulate(cfg)
    for key in ("y", "ym", "u", "yTwin"):
        rec["trace_" + key] = rel_err(js["trace"][key], out[key])
    twin = ref.make_twin(cfg)
    rec["zoh"] = max(rel_err(js["Ad"], twin.Ad), rel_err(js["Bd"], twin.Bd), rel_err(js["Ed"], twin.Ed))
    if L is not None:
        rec["kalman"] = rel_err(js["L"], L)
    m = case["metrics"]
    rm = ref.step_metrics(out["t"], out["y"], out["u"], m["tStep"], m["y0"], m["r1"], tEnd=m["tEnd"])
    rec["metrics"] = max(rel_err([as_float(js["metrics"][k])], [rm[k]]) for k in rm)
    g = dict(Kp=1.0, Ki=0.0, Kd=0.0, Tf=0.01, integrator="forward")
    g.update(cfg["pid"])
    rmar = ref.margins(ref.loop_fn(twin, g, cfg["Ts"]), ref.grid(cfg["Ts"]))
    rec["margins"] = max(rel_err([as_float(js["margins"][k])], [rmar[k]]) for k in rmar)
    if "relay" in case:
        rr = relay_ref(case, cfg, twin)
        e = rel_err(js["relay"]["y"], rr["y"])
        if rr["ok"] != js["relay"]["ok"]:
            e = math.inf
        elif rr["ok"]:
            e = max(e, rel_err([as_float(js["relay"]["Ku"]), as_float(js["relay"]["Tu"])], [rr["Ku"], rr["Tu"]]))
        rec["relay"] = e
    if "arx" in case:
        rec.update(arx_ref(case, cfg, twin, js["arx"]))
        rec["prbs"] = rel_err(js["prbs"], ref.prbs(200, case["arx"]["hold"]))
    return rec


TOLS = {"trace_y": TOL_TRACE, "trace_ym": TOL_TRACE, "trace_u": TOL_TRACE, "trace_yTwin": TOL_TRACE, "zoh": 1e-10,
        "kalman": TOL_GAIN, "metrics": TOL_METRIC, "margins": TOL_FREQ, "relay": TOL_TRACE, "arx_data": TOL_TRACE, "arx": TOL_ARX, "prbs": 0.0}
LABELS = {
    "trace_y": "Plant output trace (every sample)", "trace_ym": "Measured output trace (noise, quantisation)",
    "trace_u": "Controller output trace", "trace_yTwin": "Twin prediction trace", "zoh": "ZOH matrices Ad, Bd, Ed",
    "kalman": "Kalman observer gain L", "metrics": "Step metrics (11 per case)", "margins": "GM, PM, crossovers, Ms",
    "relay": "Relay autotune trace, Ku, Tu", "arx_data": "PRBS experiment data on RK4 plant", "arx": "ARX least squares parameters", "prbs": "PRBS sequence",
}


def main():
    warnings.filterwarnings("ignore", category=RuntimeWarning)
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", type=int, default=300)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--engine", default="src/engine")
    ap.add_argument("--json", default=None)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()
    rng = random.Random(args.seed)
    cases = [random_case(rng, i) for i in range(args.cases)]
    with tempfile.TemporaryDirectory() as tmp:
        cin, cout = os.path.join(tmp, "cases.json"), os.path.join(tmp, "out.json")
        with open(cin, "w") as fh:
            json.dump(cases, fh)
        t0 = time.time()
        proc = subprocess.run(["node", os.path.join(os.path.dirname(__file__), "run_cases.mjs"), cin, cout, args.engine],
                              capture_output=True, text=True)
        if proc.returncode != 0:
            print("engine crashed:\n" + proc.stderr[-2000:])
            sys.exit(2)
        t_js = time.time() - t0
        with open(cout) as fh:
            js = json.load(fh)
    t0 = time.time()
    worst, fails, counts, allv = {}, [], {}, {}
    for case, res in zip(cases, js):
        try:
            rec = compare(case, res)
        except Exception as exc:  # a crash in comparison counts as a failure
            fails.append((case["id"], "exception", repr(exc)))
            continue
        for k, v in rec.items():
            counts[k] = counts.get(k, 0) + 1
            worst[k] = max(worst.get(k, 0.0), v)
            allv.setdefault(k, []).append(v)
            if not (v <= TOLS[k]):
                fails.append((case["id"], k, v))
    t_py = time.time() - t0
    summary = {"cases": args.cases, "seed": args.seed, "checks": [], "failures": len(fails)}
    if not args.quiet:
        print(f"Differential test: {args.cases} random cases, seed {args.seed} (engine {t_js:.1f} s, reference {t_py:.1f} s)\n")
        print(f"| {'Check':44s} | {'Cases':>5s} | {'Median error':>12s} | {'Worst error':>11s} | {'Tolerance':>9s} | Result |")
        print(f"|{'-' * 46}|{'-' * 7}|{'-' * 14}|{'-' * 13}|{'-' * 11}|--------|")
    for k in TOLS:
        if k not in counts:
            continue
        ok = all(f[1] != k for f in fails)
        med = float(np.median(allv[k]))
        summary["checks"].append(dict(check=LABELS[k], cases=counts[k], median=med, worst=worst[k], tol=TOLS[k], ok=ok))
        if not args.quiet:
            print(f"| {LABELS[k]:44s} | {counts[k]:5d} | {med:12.1e} | {worst[k]:11.1e} | {TOLS[k]:9.0e} | {'pass' if ok else 'FAIL':6s} |")
    if args.json:
        with open(args.json, "w") as fh:
            json.dump(summary, fh, indent=1)
    if fails:
        print(f"\n{len(fails)} mismatches, first few:")
        for f in fails[:10]:
            print("  case", f)
        sys.exit(1)
    if not args.quiet:
        print("\nAll checks passed.")


if __name__ == "__main__":
    main()
