"""Bug injection (mutation testing).

Each mutant is a small, realistic bug planted in a copy of the engine. The
unit tests and a short differential run are executed against every mutant;
a mutant is "killed" when at least one of them fails. A surviving mutant
would mean the verification has a blind spot.

Usage: python verify/mutate.py [--cases N] [--json OUT]
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

MUTANTS = [
    ("pid.js", "this.ad = p.Tf / (p.Tf + this.Ts);", "this.ad = this.Ts / (p.Tf + this.Ts);",
     "Derivative filter pole computed from the wrong time constant"),
    ("pid.js", "(Ts / this.Tt) * (this.uPrev - this.vPrev)", "(Ts / this.Tt) * (this.vPrev - this.uPrev)",
     "Back-calculation anti-windup with the wrong sign"),
    ("pid.js", "vTry > p.umax && inc > 0", "vTry > p.umax && inc < 0",
     "Clamping anti-windup tests the wrong direction"),
    ("pid.js", "else inc = p.Ki * Ts * this.ePrev;", "else inc = p.Ki * Ts * e;",
     "Forward Euler integrator uses the current error (one sample early)"),
    ("pid.js", "p.Kp * (p.b * r - y)", "p.Kp * (r - y)",
     "Setpoint weight b ignored on the P term"),
    ("pid.js", "Math.min(p.umax, Math.max(p.umin, v))", "Math.min(p.umax, v)",
     "Lower actuator limit not applied"),
    ("models.js", "M[i][n] = B[i] * Ts;", "M[i][n] = B[i];",
     "ZOH input matrix not scaled by the sample time"),
    ("models.js", "nd: Math.round(lin.delay / Ts) });", "nd: Math.round(lin.delay / Ts) + 1 });",
     "Twin dead time off by one sample"),
    ("models.js", "2 * k2[i] + 2 * k3[i]", "2 * k2[i] + k3[i]",
     "Wrong RK4 weight in the real plant integrator"),
    ("linalg.js", "(k % 2 ? -1 : 1) * c[k]", "c[k]",
     "Pade denominator built with the wrong signs (expm)"),
    ("loop.js", "Math.floor(m / this.quant + 0.5)", "Math.floor(m / this.quant)",
     "Sensor quantiser truncates instead of rounding"),
    ("metrics.js", "const tol = band * Math.abs(span);", "const tol = 0.05 * Math.abs(span);",
     "Settling band fixed at 5 % instead of the requested band"),
    ("metrics.js", "const t10 = crossTime(0.1)", "const t10 = crossTime(0.05)",
     "Rise time measured from 5 % instead of 10 %"),
    ("freq.js", "cx.expj(-w * Ts * spec.nd)", "cx.expj(w * Ts * spec.nd)",
     "Dead time adds phase lead instead of lag"),
    ("freq.js", "else I = cx.div([kiTs, 0], zm1);", "else I = cx.div([kiTs, 0], z);",
     "Integrator transfer function missing its pole at z = 1"),
    ("observer.js", "const L = Ad.map(row => row.reduce((s, a, k) => s + a * PC[k], 0) / S);",
     "const L = PC.map(v => v / S);", "Filter gain used where the predictor gain is needed"),
    ("autotune.js", "const Ku = 4 * h / (Math.PI", "const Ku = 2 * h / (Math.PI",
     "Relay describing function off by a factor of two"),
    ("ident.js", "for (let i = 1; i <= na; i++) row.push(-y[k - i]);", "for (let i = 1; i <= na; i++) row.push(y[k - i]);",
     "ARX regressor with the wrong sign on past outputs"),
    ("rng.js", "Math.cos(2 * Math.PI * u2)", "Math.sin(2 * Math.PI * u2)",
     "Box-Muller noise uses the other branch (breaks replay)"),
    ("linalg.js", "    const f = (2 * d) / vv;\n    for (let i = k; i < m; i++) b[i] -= f * v[i];",
     "    const f = d / vv;\n    for (let i = k; i < m; i++) b[i] -= f * v[i];",
     "Householder reflection applied to the target with the wrong scale"),
]


def run(cmd, env=None):
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, env=env, timeout=900)
    return p.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", type=int, default=60)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    src = os.path.join(ROOT, "src", "engine")
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        for n, (fname, old, new, desc) in enumerate(MUTANTS, 1):
            eng = os.path.join(tmp, f"m{n}")
            shutil.copytree(src, eng)
            path = os.path.join(eng, fname)
            text = open(path).read()
            if text.count(old) != 1:
                print(f"mutant {n}: pattern not found exactly once in {fname}")
                sys.exit(2)
            open(path, "w").write(text.replace(old, new))
            env = dict(os.environ, ENGINE_DIR=eng)
            unit = run(["node", "--test", "tests/engine.test.mjs"], env) != 0
            diff = run([sys.executable, "verify/differential.py", "--cases", str(args.cases), "--engine", eng, "--quiet"]) != 0
            rows.append(dict(n=n, file=fname, bug=desc, unit=unit, diff=diff, killed=unit or diff))
            print(f"| {n:2d} | {desc:66s} | {'caught' if unit else '-':6s} | {'caught' if diff else '-':6s} | {'killed' if unit or diff else 'SURVIVED'} |", flush=True)
    killed = sum(r["killed"] for r in rows)
    print(f"\n{killed} of {len(rows)} mutants killed")
    if args.json:
        json.dump(rows, open(args.json, "w"), indent=1)
    sys.exit(0 if killed == len(rows) else 1)


if __name__ == "__main__":
    main()
