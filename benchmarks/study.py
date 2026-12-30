"""The experiments behind docs/report.md. Writes benchmarks/study.json and the figures.

python benchmarks/study.py
Every method sees the same arm, the same cells and the same x-y ruler readings.
"""
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from armtune import Arm, BayesCalibrator, SimArm, Unreachable

HERE = Path(__file__).parent
BUDGETS = (1, 2, 3, 5, 9, 18)
METHODS = ("none", "shift", "lookup", "least squares", "bayes")
LABEL = {"none": "Not calibrated", "shift": "One average shift", "lookup": "Correct each cell (interpolated)",
         "least squares": "Arm model, no prior", "bayes": "Arm model with prior (armtune)"}


def off_grid(rng, n=16):
    """Points inside the grid but at least 2 cm from every cell."""
    g, out = np.array(list(Arm().grid.values())), []
    while len(out) < n:
        p = rng.uniform(g.min(0), g.max(0))
        if np.linalg.norm(g - p, axis=1).min() > 2:
            out.append(np.append(p, Arm().grip_z))
    return out


def safe(arm, f):
    def command(p):
        try:
            return f(p)
        except Unreachable:
            return arm.ik(p)
    return command


def shifted(arm, pts, miss, local):
    """Aim off by the miss already seen: averaged everywhere, or weighted toward nearby cells."""
    P, M = np.array(pts), np.array(miss)

    def f(p):
        w = 1 / (np.linalg.norm(P - p[:2], axis=1) ** 2 + 1e-6) if local else np.ones(len(P))
        return arm.ik(p - np.append(w @ M / w.sum(), 0.0))
    return safe(arm, f)


def trial(a):
    seed, budgets, sim_kw = a
    arm, rng = Arm(), np.random.default_rng(10_000 + seed)
    sim, pts = SimArm(arm, seed=seed, **sim_kw), off_grid(rng)
    cells = np.concatenate([rng.permutation(list(arm.grid)) for _ in range(2)])
    rec = [(c, arm.ik(arm.target(c))) for c in cells[: max(budgets)]]
    rec = [(c, q, sim.place(q)[:2]) for c, q in rec]
    out = {}
    for n in budgets:
        xy = [arm.target(c)[:2] for c, _, _ in rec[:n]]
        miss = [m - t for (_, _, m), t in zip(rec, xy)]
        cmd = {"none": arm.ik, "shift": shifted(arm, xy, miss, False), "lookup": shifted(arm, xy, miss, True)}
        for name, sd in (("least squares", [200.0] * 5), ("bayes", (5, 5, 5, 5, 4))):
            cal = BayesCalibrator(arm, prior_sd=sd)
            cal.records = [{"cell": c, "q": list(q), "measured": [*m, None]} for c, q, m in rec[:n]]
            try:
                cal._fit()
                cmd[name] = safe(arm, cal.command)
            except np.linalg.LinAlgError:
                cmd[name] = arm.ik
            if name == "bayes":  # is its stated uncertainty honest? 90% ellipse at points it never saw
                hit = []
                for p in pts:
                    q = cmd[name](p)
                    J = cal._jac(q, cal.theta)[:2]
                    d = sim._land(q, 0.0)[:2] - cal.predict(q)[:2]
                    hit.append(d @ np.linalg.solve(J @ cal.cov @ J.T + 1e-9 * np.eye(2), d) <= 4.605)
        out[n] = {m: (sim.table_error(cmd[m]), sim.table_error(cmd[m], pts)) for m in METHODS}
        out[n]["covered"] = float(np.mean(hit))
    return out


def ci(x, rng=np.random.default_rng(0)):
    x = np.asarray(x)
    b = x[rng.integers(0, len(x), (4000, len(x)))].mean(1)
    return [round(float(v), 2) for v in (x.mean(), *np.percentile(b, [2.5, 97.5]))]


SWEEPS = {
    "link_sd": ("Wrong link lengths, spread (cm)", (0, 0.1, 0.3, 0.6, 1.0)),
    "offset_sd": ("Joint offsets, spread (deg). Prior assumes 5", (1, 3, 6, 10)),
    "gain_sd": ("Servo gain error, spread (%)", (0, 0.02, 0.05, 0.08)),
    "play_sd": ("Random play per move, spread (deg)", (0, 0.4, 0.8, 1.6)),
}


def main(arms=120, sweep_arms=60):
    with ProcessPoolExecutor(max(2, min(8, (os.cpu_count() or 4) - 2))) as ex:
        R = list(ex.map(trial, [(s, BUDGETS, {}) for s in range(arms)], chunksize=5))
        jobs = [(k, v, s) for k, (_, vs) in SWEEPS.items() for v in vs for s in range(sweep_arms)]
        S = list(ex.map(trial, [(1000 + s, (9,), {k: v}) for k, v, s in jobs], chunksize=8))
    res = {"arms": arms, "sweep_arms": sweep_arms, "budgets": BUDGETS, "main": {}, "coverage90": {}, "sweeps": {}}
    for w, where in enumerate(("grid", "off_grid")):
        res["main"][where] = {m: [ci([r[n][m][w] for r in R]) for n in BUDGETS] for m in METHODS}
    res["coverage90"] = [ci([r[n]["covered"] for r in R]) for n in BUDGETS]
    res["paired_9_off_grid"] = {m: ci([r[9][m][1] - r[9]["bayes"][1] for r in R]) for m in METHODS[:-1]}
    res["wins_9_off_grid"] = {m: float(np.mean([r[9]["bayes"][1] < r[9][m][1] for r in R])) for m in METHODS[:-1]}
    for k, (_, vs) in SWEEPS.items():
        res["sweeps"][k] = {str(v): {m: ci([o[9][m][1] for (kk, vv, _), o in zip(jobs, S) if kk == k and vv == v]) for m in METHODS}
                            | {"covered": ci([o[9]["covered"] for (kk, vv, _), o in zip(jobs, S) if kk == k and vv == v])} for v in vs}
    # which error combinations can x-y readings over the whole grid tell apart?
    cal = BayesCalibrator(Arm())
    J = cal._grid_jac()[:, :2].reshape(-1, 5)
    u, s, vt = np.linalg.svd(J, full_matrices=False)
    res["identifiability"] = {"singular_values": s.round(4).tolist(), "directions": vt.round(2).tolist()}
    (HERE / "study.json").write_text(json.dumps(res, indent=1) + "\n")
    report(res)
    figures(res)


def report(r):
    for where, d in r["main"].items():
        print(f"\n{where}: mean miss in mm [95% CI]\n{'':<16}" + "".join(f"{n:>19}" for n in r["budgets"]))
        for m, v in d.items():
            print(f"{m:<16}" + "".join(f"{a:>7.2f} [{b:.2f},{c:.2f}]".rjust(19) for a, b, c in v))
    print("\n90% ellipse coverage", [c[0] for c in r["coverage90"]])
    print("other minus bayes, off grid, n=9", r["paired_9_off_grid"], "\nbayes better on", r["wins_9_off_grid"])
    for k, d in r["sweeps"].items():
        print(f"\n{k} (off grid, n=9)")
        for v, m in d.items():
            print(f"  {v:>5} " + "  ".join(f"{a} {b[0]:.2f}" for a, b in m.items()))
    print("\nsingular values", r["identifiability"])


def figures(r):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"none": "#777777", "shift": "#d9822b", "lookup": "#3a8f5c", "least squares": "#b0413e", "bayes": "#123f8c"}
    mk = {"none": "", "shift": "s", "lookup": "^", "least squares": "v", "bayes": "D"}
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "font.size": 10})
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.3), sharey=True)
    for a, where, t in zip(ax, ("grid", "off_grid"), ("On the grid cells", "At points never measured")):
        for m in METHODS:
            v = np.array(r["main"][where][m])
            a.plot(r["budgets"], v[:, 0], color=col[m], marker=mk[m], lw=2, ls="--" if m == "none" else "-", label=LABEL[m])
            a.fill_between(r["budgets"], v[:, 1], v[:, 2], color=col[m], alpha=.13, lw=0)
        a.set(title=t, xlabel="Placements measured", xscale="log", ylim=(0, 20))
        a.set_xticks(r["budgets"], r["budgets"])
        a.minorticks_off()
        a.grid(axis="y", alpha=.25)
    ax[0].set_ylabel("Average miss (mm), 95% CI")
    ax[1].legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(HERE.parent / "docs/img/main.png", dpi=150)
    fig, ax = plt.subplots(1, 4, figsize=(13, 3.6))
    for a, (k, (t, vs)) in zip(ax, SWEEPS.items()):
        x = [v * 100 if k == "gain_sd" else v for v in vs]
        for m in ("none", "shift", "lookup", "bayes"):
            v = np.array([r["sweeps"][k][str(q)][m] for q in vs])
            a.plot(x, v[:, 0], color=col[m], marker=mk[m], lw=2, ls="--" if m == "none" else "-", label=LABEL[m])
            a.fill_between(x, v[:, 1], v[:, 2], color=col[m], alpha=.13, lw=0)
        a.set(ylim=(0, None))
        a.set_xlabel(t, fontsize=9)
        a.grid(axis="y", alpha=.25)
    ax[0].set_ylabel("Miss at new points (mm)")
    ax[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(HERE.parent / "docs/img/stress.png", dpi=150)


if __name__ == "__main__":
    main()
