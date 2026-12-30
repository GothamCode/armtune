"""Compare calibration methods on simulated arms. Every method gets the same number of placements.

python benchmarks/run.py            writes benchmarks/results.json and docs/benchmark.png
"""
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from armtune import Arm, BayesCalibrator, BayesOpt, SimArm

BUDGETS = (4, 8, 16, 32, 48)
ARMS = 40
PROBE = ("A1", "B2", "C3", "C1")  # one score for the black-box methods = these four placements
BOUNDS = [(-8, 8)] * 4 + [(-2, 8)]
HERE = Path(__file__).parent


def with_theta(arm, theta):
    c = BayesCalibrator(arm)
    c.theta = np.asarray(theta, float)
    return c.command


def scalar(kind, seed):
    arm = Arm()
    sim, opt, rng = SimArm(arm, seed=seed), BayesOpt(BOUNDS, seed=seed), np.random.default_rng(seed)
    lo, hi = np.array(BOUNDS).T
    out, tried = {}, []
    for n in range(4, max(BUDGETS) + 1, 4):
        th = opt.ask() if kind == "bo" else (np.zeros(5) if n == 4 else rng.uniform(lo, hi))
        cmd = with_theta(arm, th)
        s = np.mean([np.linalg.norm(sim.place(cmd(arm.target(c)))[:2] - arm.target(c)[:2]) for c in PROBE])
        opt.tell(th, s)
        tried.append((s, th))
        if n in BUDGETS:
            pick = opt.best() if kind == "bo" else min(tried, key=lambda v: v[0])[1]
            out[n] = sim.table_error(with_theta(arm, pick))
    return out


def model(kind, seed):
    arm = Arm()
    sim, cal, rng = SimArm(arm, seed=seed), BayesCalibrator(arm), np.random.default_rng(seed)
    out, cells = {}, list(arm.grid)
    for n in range(1, max(BUDGETS) + 1):
        c = cal.ask() if kind == "active" else cells[rng.integers(len(cells))]
        q = cal.command(arm.target(c))
        cal.tell(q, sim.place(q)[:2], c)
        if n in BUDGETS:
            out[n] = sim.table_error(cal.command)
    return out


METHODS = {"Random search, one score": (scalar, "random"), "Bayesian optimization, one score": (scalar, "bo"),
           "Bayesian calibration, random cells": (model, "random"), "Bayesian calibration, chosen cells": (model, "active")}


def job(a):
    name, seed = a
    f, k = METHODS[name]
    return name, f(k, seed)


def main():
    arm = Arm()
    base = [SimArm(arm, seed=s).table_error(arm.ik) for s in range(ARMS)]
    got = {m: [] for m in METHODS}
    with ProcessPoolExecutor(4) as ex:
        for name, r in ex.map(job, [(m, s) for m in METHODS for s in range(ARMS)], chunksize=4):
            got[name].append([r[b] for b in BUDGETS])
    res = {"arms": ARMS, "placements": BUDGETS, "uncalibrated_mm": round(float(np.mean(base)), 2), "mean_mm": {}, "p90_mm": {}}
    print(f"uncalibrated {np.mean(base):.1f} mm\n{'placements':<38}" + "".join(f"{b:>7}" for b in BUDGETS))
    for m, v in got.items():
        v = np.array(v)
        res["mean_mm"][m] = v.mean(0).round(2).tolist()
        res["p90_mm"][m] = np.percentile(v, 90, axis=0).round(2).tolist()
        print(f"{m:<38}" + "".join(f"{x:>7.1f}" for x in v.mean(0)) + "   worst 10%: " + "".join(f"{x:>6.1f}" for x in np.percentile(v, 90, axis=0)))
    (HERE / "results.json").write_text(json.dumps(res, indent=2) + "\n")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(8, 4.6))
    ax.axhline(res["uncalibrated_mm"], color="#777", ls="--", lw=1.5)
    ax.text(48, res["uncalibrated_mm"] + .3, "Not calibrated", ha="right", color="#555")
    for (m, v), c, mk in zip(res["mean_mm"].items(), ("#9a9a9a", "#d9822b", "#5b8fd6", "#123f8c"), "s^oD"):
        ax.plot(BUDGETS, v, color=c, marker=mk, lw=2.2, label=m)
    ax.set(xlabel="Placements measured", ylabel="Average miss (mm)", ylim=(0, None), xticks=BUDGETS,
           title=f"Average miss across the grid, {ARMS} simulated arms")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", alpha=.25)
    ax.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(HERE.parent / "docs" / "benchmark.png", dpi=150)


if __name__ == "__main__":
    main()
