"""Generate the README figures (SVG) and results tables from real engine runs.

Runs tools/export_figdata.mjs with Node, then plots with matplotlib.
Usage: python tools/figures.py [--out docs]
"""

import argparse
import json
import math
import os
import subprocess
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams.update({
    "svg.hashsalt": "pid-digital-twin", "font.size": 9, "axes.grid": True, "grid.alpha": 0.3,
    "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 100, "svg.fonttype": "none",
})
C = {"real": "#2563eb", "twin": "#ea580c", "ref": "#6b7385", "u": "#059669", "res": "#9333ea", "bad": "#b91c1c"}
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def save(fig, out, name):
    fig.tight_layout()
    fig.savefig(os.path.join(out, name), format="svg", metadata={"Date": None})
    plt.close(fig)


def fmt(v, d=3):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "n/a"
    return f"{v:.{d}g}"


def fig_steps(d, out):
    fig, axes = plt.subplots(2, 3, figsize=(10, 4.6), sharex="col", gridspec_kw={"height_ratios": [2, 1]})
    for j, (pid, s) in enumerate(d["steps"].items()):
        tu = 60.0 if pid == "thermal" else 1e-3
        t = [v / tu for v in s["t"]]
        ax = axes[0, j]
        ax.plot(t, s["r"], "--", color=C["ref"], lw=1, label="setpoint")
        ax.plot(t, s["ymReal"], color=C["real"], lw=1.2, label=f"real plant ({s['realChange']})")
        ax.plot(t, s["yTwin"], ":", color=C["twin"], lw=1.6, label="twin model")
        ax.set_title(s["name"])
        ax.set_ylabel(s["unit"])
        ax.legend(fontsize=7, loc="lower right")
        ax = axes[1, j]
        ax.plot(t, s["uReal"], color=C["u"], lw=1)
        ax.set_ylabel(s["uunit"])
        ax.set_xlabel("time (min)" if pid == "thermal" else "time (ms)")
    save(fig, out, "step_responses.svg")


def fig_antiwindup(d, out):
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7, 4.4), sharex=True)
    names = {"none": "no anti-windup", "clamp": "clamping", "backcalc": "back-calculation"}
    cols = {"none": C["bad"], "clamp": C["u"], "backcalc": C["real"]}
    for k, v in d["antiwindup"].items():
        t = [x / 60 for x in v["t"]]
        a1.plot(t, v["y"], color=cols[k], lw=1.3, label=f"{names[k]} (overshoot {v['m']['overshoot']:.1f} %)")
        a2.plot(t, v["u"], color=cols[k], lw=1.1)
    a1.axhline(21, ls="--", color=C["ref"], lw=1)
    a1.set_ylabel("room temperature (degC)")
    a1.legend(fontsize=8)
    a2.set_ylabel("heater (W)")
    a2.set_xlabel("time (min)")
    a1.set_title("Heater saturates during warm up: integrator windup and its cures")
    save(fig, out, "antiwindup.svg")


def fig_bode(d, out):
    s = d["steps"]["motor_position"]
    b, m = s["bode"], s["margins"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7, 4.6), sharex=True)
    a1.semilogx(b["w"], b["mag"], color=C["real"])
    a1.axhline(0, color=C["ref"], ls="--", lw=1)
    a2.semilogx(b["w"], b["ph"], color=C["res"])
    a2.axhline(-180, color=C["ref"], ls="--", lw=1)
    for ax in (a1, a2):
        ax.axvline(m["wgc"], color=C["u"], lw=1, ls=":")
        ax.axvline(m["wpc"], color=C["twin"], lw=1, ls=":")
    a1.set_ylabel("|L| (dB)")
    a2.set_ylabel("phase (deg)")
    a2.set_xlabel("frequency (rad/s), up to Nyquist")
    a1.set_title(f"Position loop: GM {m['gm']:.1f} dB at {m['wpc']:.0f} rad/s, PM {m['pm']:.1f} deg at {m['wgc']:.0f} rad/s, Ms {m['ms']:.2f}")
    save(fig, out, "bode_position.svg")


def fig_residual(d, out):
    r = d["residual"]
    t = [x * 1e3 for x in r["t"]]
    fig, axes = plt.subplots(3, 1, figsize=(8, 5.6), sharex=True, gridspec_kw={"height_ratios": [2, 1, 1.4]})
    axes[0].plot(t, r["ym"], color=C["real"], lw=0.9, label="measured")
    axes[0].plot(t, r["yTwin"], color=C["twin"], lw=1.2, ls="--", label="twin prediction")
    axes[0].plot(t, r["r"], color=C["ref"], lw=1, ls=":", label="setpoint")
    axes[0].set_ylabel("speed (rpm)")
    axes[0].legend(fontsize=7, loc="lower left")
    axes[1].plot(t, r["u"], color=C["u"], lw=1)
    axes[1].set_ylabel("voltage (V)")
    axes[2].plot(t, r["residual"], color=C["ref"], lw=0.6, alpha=0.6, label="innovation")
    axes[2].plot(t, r["resFilt"], color=C["res"], lw=1.4, label="filtered residual")
    th = r["threshold"]
    axes[2].axhspan(-th, th, color=C["u"], alpha=0.08)
    axes[2].axhline(th, color=C["bad"], lw=0.8, ls="--")
    axes[2].axhline(-th, color=C["bad"], lw=0.8, ls="--")
    lo, hi = axes[2].get_ylim()
    axes[2].fill_between(t, lo, hi, where=[a > 0 for a in r["alarm"]], color=C["bad"], alpha=0.12, step="post", label="alarm")
    axes[2].set_ylim(lo, hi)
    axes[2].set_ylabel("rpm")
    axes[2].set_xlabel("time (ms)")
    axes[2].legend(fontsize=7, loc="lower left", ncol=3)
    for e in r["events"]:
        for ax in axes:
            ax.axvline(e["t"] * 1e3, color="k", lw=0.6, alpha=0.4)
        axes[0].annotate(e["label"], (e["t"] * 1e3, axes[0].get_ylim()[1]), fontsize=6.5, rotation=90, va="top", ha="right")
    axes[0].set_title("Twin as fault detector: scripted faults on the real plant, speed loop")
    save(fig, out, "twin_residual.svg")


def fig_autotune(d, out):
    a = d["autotune"]["thermal"]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6))
    n = a["noisy"]
    t = [x / 60 for x in n["t"]]
    k = [i for i, x in enumerate(t) if x <= 60]
    a1.plot([t[i] for i in k], [n["y"][i] for i in k], color=C["real"], lw=1)
    a1.axhline(n["r"], color=C["ref"], ls="--", lw=1)
    a1.set_title(f"Relay test on the room: Ku {n['Ku']:.0f} W/K, Tu {n['Tu']:.0f} s")
    a1.set_xlabel("time (min)")
    a1.set_ylabel("measured temperature (degC)")
    cols = [C["real"], C["twin"], C["u"], C["res"]]
    for c, (key, rr) in zip(cols, a["rules"].items()):
        a2.plot([x / 60 for x in rr["t"]], rr["y"], color=c, lw=1.2, label=f"{rr['name']} (OS {rr['m']['overshoot']:.1f} %)")
    a2.axhline(21, color=C["ref"], ls="--", lw=1)
    a2.set_xlim(0, 40)
    a2.set_title("Step responses with the autotuned gains")
    a2.set_xlabel("time (min)")
    a2.legend(fontsize=7)
    save(fig, out, "autotune.svg")


def fig_ident(d, out):
    tr = d["ident"]["trace"]
    fig, ax = plt.subplots(figsize=(8, 3))
    t = [x * 1e3 for x in tr["t"]]
    ax.plot(t, tr["y"], color=C["real"], lw=1, label="measured speed (validation half)")
    ax.plot(t, tr["yhat"], color=C["twin"], lw=1.2, ls="--", label=f"ARX(3,3,1) free run simulation, fit {tr['fit']:.1f} %")
    ax.set_xlabel("time (ms)")
    ax.set_ylabel("speed (rpm)")
    ax.legend(fontsize=8, loc="lower right")
    ax.set_title("System identification from a PRBS experiment on the real plant")
    save(fig, out, "identification.svg")


def fig_verification(diff, out):
    fig, a1 = plt.subplots(figsize=(8, 3.8))
    checks = [c for c in diff["checks"] if c["worst"] > 0]
    y = list(range(len(checks)))
    a1.barh([i + 0.2 for i in y], [max(c["median"], 1e-17) for c in checks], color=C["real"], label="median", height=0.4)
    a1.barh([i - 0.2 for i in y], [c["worst"] for c in checks], color=C["twin"], label="worst", height=0.4)
    a1.scatter([c["tol"] for c in checks], y, marker="|", s=250, color="k", label="tolerance")
    a1.set_xscale("log")
    a1.set_yticks(y)
    a1.set_yticklabels([c["check"] for c in checks], fontsize=8)
    a1.set_xlabel("relative error, JavaScript engine vs Python reference")
    a1.set_title(f"Differential test: {diff['cases']} random plants, controllers and scenarios")
    a1.legend(fontsize=7, loc="lower right")
    save(fig, out, "verification.svg")


def fig_architecture(out):
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

    fig, ax = plt.subplots(figsize=(10, 4.8))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 50)
    ax.axis("off")

    def box(x, y, w, h, title, body, color):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.2", fc=color, ec="#3b4252", lw=1, alpha=0.9))
        ax.text(x + w / 2, y + h - 2.2, title, ha="center", va="top", fontsize=9, weight="bold")
        ax.text(x + w / 2, y + h - 6.2, body, ha="center", va="top", fontsize=7, linespacing=1.4)

    def arrow(p, q, text="", dy=1.2, style="-|>", ls="-"):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=10, lw=1.1, color="#3b4252", ls=ls))
        if text:
            ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + dy, text, ha="center", fontsize=7, color="#3b4252")

    blue, orange, green, grey, purple = "#dbe7fd", "#fde5d4", "#d5f2e6", "#eceef2", "#efe3fb"
    box(1, 33, 14, 12, "Setpoint", "operator slider\nor step profile", grey)
    box(21, 33, 18, 12, "Digital PID", "P, I, filtered D\nsetpoint weights b, c\nsaturation, anti-windup", blue)
    box(45, 33, 22, 12, "Real plant", "nonlinear ODE, RK4 sub-steps\nZOH input, dead time\nfriction, faults, load", orange)
    box(73, 33, 22, 12, "Sensor", "bias fault, Gaussian noise\n(seeded), quantisation", orange)
    box(45, 14, 22, 13, "Digital twin", "exact ZOH linear model\nor identified ARX model\nKalman predictor (DARE)", green)
    box(73, 14, 22, 13, "Residual monitor", "innovation, EWMA filter\nthreshold alarm", green)
    box(1, 1, 94, 9, "", "", purple)
    ax.text(48, 7.6, "Analysis on the twin model", ha="center", fontsize=9, weight="bold")
    ax.text(48, 3.2, "step metrics (rise, overshoot, settling, IAE)   |   Bode, gain and phase margins, Ms   |   relay autotune (Ku, Tu)   |   PRBS + ARX identification",
            ha="center", fontsize=7)
    arrow((15.8, 39), (20.2, 39), "r")
    arrow((39.8, 39), (44.2, 39), "u")
    arrow((67.8, 39), (72.2, 39), "y")
    arrow((56, 49), (56, 45.8), "")
    ax.text(57, 48.6, "disturbance d", fontsize=7)
    ax.add_patch(FancyArrowPatch((84, 32.2), (84, 29.5), arrowstyle="-", lw=1.1, color="#3b4252"))
    ax.add_patch(FancyArrowPatch((84, 29.5), (26, 29.5), arrowstyle="-", lw=1.1, color="#3b4252"))
    arrow((26, 29.5), (26, 32.2), "")
    ax.text(57, 30.3, "measurement y_m (feedback)", fontsize=7, ha="center")
    arrow((84, 29.5), (84, 27.8), "")
    arrow((36, 32.2), (44.2, 22), "u", dy=-2.5)
    arrow((67.8, 23), (72.2, 23), "y_hat")
    arrow((72.2, 17.5), (67.8, 17.5), "innovation", dy=-2.6)
    arrow((56, 13.2), (56, 10.8), "", style="<|-|>", ls="--")
    save(fig, out, "architecture.svg")


def tables(d, diff, mut):
    L = []
    L.append("## Step response, default tuning (real plant with an unmodelled change vs twin model)\n")
    L.append("| Plant | Real plant change | Rise time | Overshoot | Settling (2 %) | GM | PM | Ms |")
    L.append("|---|---|---|---|---|---|---|---|")
    for pid, s in d["steps"].items():
        m, mt, g = s["mReal"], s["mTwin"], s["margins"]
        unit, k = ("s", 1) if pid == "thermal" else ("ms", 1e3)
        L.append(f"| {s['name']} | {s['realChange']} | {fmt(m['riseTime'] * k)} {unit} (twin {fmt(mt['riseTime'] * k)}) | "
                 f"{fmt(m['overshoot'])} % (twin {fmt(mt['overshoot'])}) | {fmt(m['settlingTime'] * k)} {unit} (twin {fmt(mt['settlingTime'] * k)}) | "
                 f"{fmt(g['gm'])} dB | {fmt(g['pm'])} deg | {fmt(g['ms'])} |")
    L.append("\n## Anti-windup, heated room warm up from 5 to 21 degC (heater saturated)\n")
    L.append("| Anti-windup | Overshoot | Settling (2 %) | IAE (K s) |")
    L.append("|---|---|---|---|")
    names = {"none": "none", "clamp": "clamping", "backcalc": "back-calculation"}
    for k, v in d["antiwindup"].items():
        L.append(f"| {names[k]} | {fmt(v['m']['overshoot'])} % | {fmt(v['m']['settlingTime'] / 60)} min | {fmt(v['m']['iae'], 4)} |")
    L.append("\n## Relay autotune: ultimate point found by the relay vs exact value from the model\n")
    L.append("| Plant | Exact Ku | Exact Tu | Relay, clean sensor | Relay, real sensor (noise, quantisation) |")
    L.append("|---|---|---|---|---|")
    for pid, a in d["autotune"].items():
        e, c, n = a["exact"], a["clean"], a["noisy"]
        L.append(f"| {d['steps'][pid]['name']} | {fmt(e['Ku'], 4)} | {fmt(e['Tu'], 4)} s | Ku {fmt(c['Ku'], 4)} ({(c['Ku'] / e['Ku'] - 1) * 100:+.0f} %), Tu {fmt(c['Tu'], 4)} s ({(c['Tu'] / e['Tu'] - 1) * 100:+.0f} %) | "
                 f"Ku {fmt(n['Ku'], 4)} ({(n['Ku'] / e['Ku'] - 1) * 100:+.0f} %), Tu {fmt(n['Tu'], 4)} s ({(n['Tu'] / e['Tu'] - 1) * 100:+.0f} %) |")
    L.append("\n## Autotuned gains applied to the real plant\n")
    L.append("| Plant | Rule | Overshoot | Settling (2 %) | Phase margin |")
    L.append("|---|---|---|---|---|")
    for pid, a in d["autotune"].items():
        unit, k = ("s", 1) if pid == "thermal" else ("ms", 1e3)
        for r in a["rules"].values():
            L.append(f"| {d['steps'][pid]['name']} | {r['name']} | {fmt(r['m']['overshoot'])} % | {fmt(r['m']['settlingTime'] * k)} {unit} | {fmt(r['pm'])} deg |")
    L.append("\n## System identification: fit vs sensor noise\n")
    L.append("| Plant | Sensor noise std | Quantisation | Validation fit | Overshoot, identified vs true | Settling, identified vs true |")
    L.append("|---|---|---|---|---|---|")
    for pid, rows in d["ident"]["sweep"].items():
        unit, k = ("s", 1) if pid == "thermal" else ("ms", 1e3)
        for r in rows:
            L.append(f"| {d['steps'][pid]['name']} | {fmt(r['noiseStd'])} {d['steps'][pid]['unit']} | {fmt(r['quant'])} | {r['fit']:.2f} % | "
                     f"{fmt(r['osId'])} % vs {fmt(r['osTrue'])} % | {fmt(r['tsId'] * k)} vs {fmt(r['tsTrue'] * k)} {unit} |")
    L.append("\n## Twin fault detection (speed loop, alarm threshold "
             f"{fmt(d['residual']['threshold'])} rpm, {d['residual']['falseAlarms']} false alarms before the first fault)\n")
    L.append("| Event at | Event | Result | Alarm active |")
    L.append("|---|---|---|---|")
    for e in d["residual"]["detection"]:
        if e["delay"] is None:
            res = "not detected"
        elif e["kind"].startswith("alarm clears") and e["delay"] == 0:
            res = "alarm had already cleared (the observer absorbs a constant bias)"
        else:
            res = f"{e['kind']} {e['delay'] * 1e3:.0f} ms"
        L.append(f"| {e['t'] * 1e3:.0f} ms | {e['event']} | {res} | {e['active'] * 1e3:.0f} ms |")
    L.append(f"\n## Differential test, {diff['cases']} random cases (seed {diff['seed']})\n")
    L.append("| Check | Cases | Median rel. error | Worst rel. error | Tolerance | Result |")
    L.append("|---|---|---|---|---|---|")
    for c in diff["checks"]:
        L.append(f"| {c['check']} | {c['cases']} | {c['median']:.1e} | {c['worst']:.1e} | {c['tol']:.0e} | {'pass' if c['ok'] else 'FAIL'} |")
    L.append(f"\n## Bug injection: {sum(m['killed'] for m in mut)} of {len(mut)} mutants killed\n")
    L.append("| # | Injected bug | File | Unit tests | Differential | Result |")
    L.append("|---|---|---|---|---|---|")
    for m in mut:
        L.append(f"| {m['n']} | {m['bug']} | {m['file']} | {'caught' if m['unit'] else '-'} | {'caught' if m['diff'] else '-'} | {'killed' if m['killed'] else 'survived'} |")
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "docs"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        f = os.path.join(tmp, "fig.json")
        subprocess.run(["node", os.path.join(ROOT, "tools", "export_figdata.mjs"), f], check=True)
        d = json.load(open(f))
    res = os.path.join(args.out, "results")
    diff = json.load(open(os.path.join(res, "differential.json")))
    mut = json.load(open(os.path.join(res, "mutation.json")))
    fig_architecture(args.out)
    fig_steps(d, args.out)
    fig_antiwindup(d, args.out)
    fig_bode(d, args.out)
    fig_residual(d, args.out)
    fig_autotune(d, args.out)
    fig_ident(d, args.out)
    fig_verification(diff, args.out)
    with open(os.path.join(res, "results.md"), "w") as fh:
        fh.write("# Measured results\n\nGenerated by `make figures` from real runs of the engine. Do not edit by hand.\n\n")
        fh.write(tables(d, diff, mut))
    print("figures and tables written to", args.out)


if __name__ == "__main__":
    main()
