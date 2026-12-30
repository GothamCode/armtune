"""Draw docs/img/demo.gif: the same bad arm before and after nine measurements."""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from armtune import Arm, BayesCalibrator, SimArm
from armtune.calibrate import apply_errors

SEED, STEPS = 1, 5  # chosen because it is typical: about 15 mm off before, 1.7 mm after
arm = Arm()
sim, cal = SimArm(arm, seed=SEED), BayesCalibrator(arm)
for c in arm.grid:
    q = cal.command(arm.target(c))
    cal.tell(q, sim.place(q)[:2], c)


def joints(q):
    """Points along the arm for the angles the joints really reach."""
    yaw, s, e, w = np.radians(apply_errors(sim.true, q, sim.theta))
    d, r, z = np.array([np.sin(yaw), np.cos(yaw)]), 0.0, arm.shoulder_height
    pts = [[0, 0, 0], [0, 0, z]]
    for length, a in ((sim.true.upper, s), (sim.true.fore, s + e), (sim.true.hand, s + e + w)):
        r, z = r + length * np.cos(a), z + length * np.sin(a)
        pts.append([*(d * r), z])
    return np.array(pts)


sides = [("Before", arm.ik, "#d0402b"), ("After 9 measurements", cal.command, "#123f8c")]
cells, paths, landed = list(arm.grid), [], []
for _, f, _ in sides:
    stops = [f(arm.target(c)) for c in cells]
    path = []
    for a, b, c in zip(stops, stops[1:] + stops[:1], cells):
        up = f(arm.target(c, 4.0))
        path += [a] * 3 + [a + (up - a) * t for t in np.linspace(0, 1, 3)] + [up + (b - up) * t for t in np.linspace(0, 1, STEPS)[1:-1]]
    paths.append(path)
    landed.append([sim._land(q, 0.0) for q in stops])
per = len(paths[0]) // len(cells)

fig = plt.figure(figsize=(9.6, 4.9), facecolor="white")
axes = [fig.add_subplot(1, 2, i + 1, projection="3d") for i in range(2)]
fig.subplots_adjust(0, 0, 1, 0.9, 0)


def draw(k):
    for ax, (name, f, col), path, land in zip(axes, sides, paths, landed):
        ax.clear()
        ax.set_axis_off()
        ax.set(xlim=(-13, 13), ylim=(0, 30), zlim=(0, 24))
        ax.set_box_aspect((26, 30, 24), zoom=1.12)
        ax.view_init(32, -62)
        for c in cells:
            x, y, _ = arm.target(c)
            t = np.linspace(0, 2 * np.pi, 40)
            ax.plot(x + 1.6 * np.cos(t), y + 1.6 * np.sin(t), 0, color="#aaaaaa", lw=1.2)
            ax.plot([x - .5, x + .5], [y, y], [0, 0], color="#aaaaaa", lw=1)
            ax.plot([x, x], [y - .5, y + .5], [0, 0], color="#aaaaaa", lw=1)
        for p in land[: k // per + 1]:
            ax.scatter(p[0], p[1], 0, color=col, s=34, depthshade=False)
        P = joints(path[k])
        ax.plot(*P.T, color="#222222", lw=6, solid_capstyle="round")
        ax.scatter(*P[1:-1].T, color=col, s=60, depthshade=False)
        ax.plot([P[-1, 0]] * 2, [P[-1, 1]] * 2, [0, P[-1, 2]], color=col, lw=1, ls=":")
        ax.set_title(f"{name}: misses by {sim.table_error(f):.1f} mm", fontsize=14, color=col, weight="bold")


FuncAnimation(fig, draw, frames=len(paths[0])).save(Path(__file__).parents[1] / "docs/img/demo.gif", PillowWriter(fps=14), dpi=80)
