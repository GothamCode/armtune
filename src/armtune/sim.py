"""A deliberately imperfect arm, for testing calibration without hardware.

It has errors the calibrator models (joint offsets, sag) and errors it does not
(servo gain, link lengths, servo steps, random play, ruler error).
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from .arm import Arm
from .calibrate import apply_errors


class SimArm:
    def __init__(self, arm: Arm, seed=None, offset_sd=3.0, sag=(1.0, 5.0), gain_sd=0.02, link_sd=0.1,
                 play_sd=0.4, step=0.4, ruler_sd=0.1):
        rng = self.rng = np.random.default_rng(seed)
        self.nominal = arm
        self.true = replace(arm, upper=arm.upper + rng.normal(0, link_sd), fore=arm.fore + rng.normal(0, link_sd),
                            hand=arm.hand + rng.normal(0, link_sd))
        self.theta = np.append(rng.normal(0, offset_sd, 4), rng.uniform(*sag))
        self.gain = 1 + rng.normal(0, gain_sd, 4)
        self.play_sd, self.step, self.ruler_sd = play_sd, step, ruler_sd

    def _land(self, q, play):
        s = self.nominal.to_servo(q)
        s = np.clip(np.round(s / self.step) * self.step, 0, 180)
        s = 90 + (s - 90) * self.gain
        actual = (s - np.asarray(self.nominal.servo_zero)) / np.asarray(self.nominal.servo_dir)
        return self.true.fk(apply_errors(self.true, actual + play, self.theta))

    def place(self, q) -> np.ndarray:
        """One real attempt, measured with a ruler."""
        return self._land(q, self.rng.normal(0, self.play_sd, 4)) + self.rng.normal(0, self.ruler_sd, 3)

    def table_error(self, command, points=None) -> float:
        """Average x-y miss in mm, without random play. command(p) -> joint angles. Default: the grid."""
        p = [self.nominal.target(c) for c in self.nominal.grid] if points is None else points
        return 10 * float(np.mean([np.linalg.norm(self._land(command(t), 0.0)[:2] - t[:2]) for t in p]))
