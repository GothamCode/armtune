"""armtune check | demo | calibrate | export"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

from .arm import Arm, Unreachable
from .calibrate import PARAMS, BayesCalibrator
from .sim import SimArm


def _arm(path):
    return Arm.load(path) if path else Arm()


def _servo(arm, q):
    names = ("base", "shoulder", "elbow", "wrist")
    return "  ".join(f"{n} {v:.1f}" for n, v in zip(names, np.clip(arm.to_servo(q), 0, 180)))


def check(a) -> int:
    arm, bad = _arm(a.arm), 0
    solve = _load(arm, a.session).command if a.session else arm.ik
    print(f"{'cell':<6}{'pickup pitch':>14}{'raised pitch':>14}")
    for c in arm.grid:
        row = []
        for lift in (0.0, arm.clearance):
            try:
                row.append(f"{solve(arm.target(c, lift))[1:].sum():.0f} deg")
            except Unreachable:
                row.append("no reach")
                bad += 1
        print(f"{c:<6}{row[0]:>14}{row[1]:>14}")
    print("Every cell is reachable." if not bad else f"{bad} positions are out of reach. Move the grid or lower the clearance.")
    return 1 if bad else 0


def demo(a) -> int:
    arm = _arm(a.arm)
    sim, cal = SimArm(arm, seed=a.seed), BayesCalibrator(arm)
    print(f"A simulated arm with bad servos misses by {sim.table_error(arm.ik):.1f} mm on average.\n")
    for i in range(a.n):
        c = cal.ask()
        q = cal.command(arm.target(c))
        cal.tell(q, sim.place(q)[:2], c)
        print(f"{i + 1:>2}. measured {c}   average miss is now {sim.table_error(cal.command):.1f} mm")
    print("\n" + "\n".join(f"{n:<9} learned {t:+.1f}  true {r:+.1f} deg" for n, t, r in zip(PARAMS, cal.theta, sim.theta)))
    print("\nSome parameters trade off against each other, so they can differ from the truth while placement is still good.")
    return 0


def _load(arm, path):
    cal = BayesCalibrator(arm)
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            for r in json.load(f)["records"]:
                cal.tell(r["q"], r["measured"], r["cell"])
    return cal


def calibrate(a) -> int:
    arm = _arm(a.arm)
    cal = _load(arm, a.session)
    print("Put the servos at the angles shown, then measure where the grip centre landed, in cm from the base.\n"
          "Type x and y, with z if you have it. Example: 0.4 18.6   Type q to stop. Progress is saved.\n")
    while True:
        c = cal.ask()
        q, t = cal.command(arm.target(c)), arm.target(c)
        print(f"#{len(cal.records) + 1}  {c}, aiming for x {t[0]:.1f} y {t[1]:.1f} z {t[2]:.1f}\n    {_servo(arm, q)}")
        try:
            line = input("    landed at: ").replace(",", " ").strip()
        except EOFError:
            line = "q"
        if line.lower() in ("q", "quit", ""):
            break
        try:
            v = [float(s) for s in line.split()]
            if len(v) not in (2, 3) or not np.isfinite(v).all():
                raise ValueError
        except ValueError:
            print("    I need two or three numbers.")
            continue
        if np.linalg.norm(np.array(v[:2]) - t[:2]) > 12:
            print("    That is more than 12 cm off. Check the units and signs, then type it again.")
            continue
        cal.tell(q, v, c)
        with open(a.session, "w", encoding="utf-8") as f:
            json.dump({"records": cal.records}, f, indent=2)
        print(f"    saved. Model uncertainty over the grid: about {10 * cal.uncertainty():.0f} mm\n")
    if cal.records:
        write_header(arm, cal, a.out)
        print(f"Wrote {a.out}. Put it next to the firmware and upload.")
        lost = []
        for c in arm.grid:
            for lift in (0.0, arm.clearance):
                try:
                    cal.command(arm.target(c, lift))
                except Unreachable:
                    lost.append(c)
        if lost:
            print(f"With the corrections, the arm can no longer fully reach {', '.join(sorted(set(lost)))}. The firmware will refuse them.\n"
                  "Refit that servo horn closer to true, or lower the clearance.")
    return 0


def write_header(arm, cal, path) -> None:
    v = {"SHOULDER_HEIGHT": arm.shoulder_height, "UPPER": arm.upper, "FORE": arm.fore, "HAND": arm.hand,
         "GRIP_Z": arm.grip_z, "CLEARANCE": arm.clearance}
    arr = {"SERVO_ZERO": arm.servo_zero, "SERVO_DIR": arm.servo_dir, "OFFSET": cal.theta[:4]}
    lines = ["// Written by armtune. Lengths in cm, angles in degrees.", "#pragma once", "namespace cal {"]
    lines += [f"const float {k} = {x:.4f}f;" for k, x in v.items()]
    lines += [f"const float {k}[4] = {{{', '.join(f'{x:.4f}f' for x in xs)}}};" for k, xs in arr.items()]
    lines += [f"const float SAG = {cal.theta[4]:.4f}f;", "}"]
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


def export(a) -> int:
    arm = _arm(a.arm)
    write_header(arm, _load(arm, a.session), a.out)
    print(f"Wrote {a.out}.")
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="armtune", description="Calibrate a cheap servo arm from a handful of ruler measurements.")
    s = p.add_subparsers(dest="cmd", required=True)
    for f, h in ((check, "can the arm reach every grid cell?"), (demo, "calibrate a simulated arm"),
                 (calibrate, "calibrate your real arm"), (export, "write calibration.h from a saved session")):
        q = s.add_parser(f.__name__, help=h)
        q.add_argument("--arm", help="arm description, JSON (default: the arm in the README)")
        if f is demo:
            q.add_argument("-n", type=int, default=8)
            q.add_argument("--seed", type=int, default=1)
        if f is check:
            q.add_argument("--session", help="include the corrections from a saved calibration")
        if f in (calibrate, export):
            q.add_argument("--session", default="session.json")
            q.add_argument("--out", default="calibration.h")
        q.set_defaults(fn=f)
    a = p.parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
