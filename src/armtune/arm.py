"""Geometry of a 4-joint arm (yaw, shoulder, elbow, wrist) with a rigid hand.

Lengths are centimetres and angles are degrees. x is right, y is forward and z is up,
measured from the point on the table under the yaw axis.

Joint angles are geometric, not servo angles:
  yaw       0 points along +y, positive turns toward +x
  shoulder  elevation of the upper arm above horizontal
  elbow     bend of the forearm relative to the upper arm (negative = elbow up)
  wrist     bend of the hand relative to the forearm
The hand's pitch is shoulder + elbow + wrist: 0 is level, -90 points straight down.
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field

import numpy as np


class Unreachable(ValueError):
    """No joint angles inside the servo limits put the hand at this point."""


def _default_grid():
    d, s = 19.0, 7.5
    return {"A1": (-s, d - s), "A2": (0.0, d - s), "A3": (s, d - s), "B1": (-s, d), "B2": (0.0, d),
            "B3": (s, d), "C1": (-s, d + s), "C2": (0.0, d + s), "C3": (s, d + s)}


@dataclass
class Arm:
    shoulder_height: float = 14.0
    upper: float = 12.1
    fore: float = 10.2
    hand: float = 14.0
    grip_z: float = 6.5
    clearance: float = 6.0
    # servo = zero + direction * joint, then limited to 0..180
    servo_zero: tuple = (90.0, 90.0, 0.0, 90.0)
    servo_dir: tuple = (1.0, -1.0, -1.0, 1.0)
    grid: dict = field(default_factory=_default_grid)

    @property
    def reach(self) -> float:
        return self.upper + self.fore + self.hand

    # ---- forward -------------------------------------------------------
    def fk(self, q) -> np.ndarray:
        """Hand position for joint angles q, shape (..., 4) -> (..., 3)."""
        yaw, s, e, w = np.moveaxis(np.radians(np.asarray(q, float)), -1, 0)
        r = self.upper * np.cos(s) + self.fore * np.cos(s + e) + self.hand * np.cos(s + e + w)
        z = self.shoulder_height + self.upper * np.sin(s) + self.fore * np.sin(s + e) + self.hand * np.sin(s + e + w)
        return np.stack([r * np.sin(yaw), r * np.cos(yaw), z], -1)

    # ---- inverse -------------------------------------------------------
    def pose(self, p, pitch) -> np.ndarray:
        """Joint angles that reach p at the given hand pitch or pitches, elbow up. nan where it is too far.

        Servo limits are not checked here.
        """
        x, y, z = p
        a = np.radians(np.asarray(pitch, float))
        wr = np.hypot(x, y) - self.hand * np.cos(a)
        wz = z - self.shoulder_height - self.hand * np.sin(a)
        c = (wr * wr + wz * wz - self.upper**2 - self.fore**2) / (2 * self.upper * self.fore)
        elbow = -np.arccos(np.where(np.abs(c) <= 1, c, np.nan))
        shoulder = np.arctan2(wz, wr) - np.arctan2(self.fore * np.sin(elbow), self.upper + self.fore * np.cos(elbow))
        q = np.degrees(np.stack([np.full_like(a, np.arctan2(x, y)), shoulder, elbow, a - shoulder - elbow], -1))
        q[..., 1:] = (q[..., 1:] + 180.0) % 360.0 - 180.0
        return q

    def ik(self, p, pitch: float = -90.0, correct=None) -> np.ndarray:
        """Joint angles that reach p, with the hand as close to `pitch` as the servos allow.

        correct: optional function applied to the angles before the servo limits are checked,
        so a calibrated command can never ask a servo to go where it cannot.
        """
        d = np.arange(0, 181)
        tries = np.stack([pitch + d, pitch - d], -1).ravel()  # nearest first, level side first
        q = self.pose(p, tries[(tries >= -90) & (tries <= 45)])
        q = q[np.isfinite(q).all(-1)]
        if len(q):
            q = correct(q) if correct else q
            ok = self.in_limits(q)
            if ok.any():
                return q[ok.argmax()]
        raise Unreachable(f"({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) cannot be reached at any hand pitch")

    # ---- servos --------------------------------------------------------
    def to_servo(self, q) -> np.ndarray:
        return np.asarray(self.servo_zero) + np.asarray(self.servo_dir) * np.asarray(q, float)

    def in_limits(self, q):
        s = self.to_servo(q)
        return np.all((s >= -1e-9) & (s <= 180 + 1e-9), axis=-1)

    # ---- grid and files ------------------------------------------------
    def target(self, cell: str, lift: float = 0.0) -> np.ndarray:
        x, y = self.grid[cell]
        return np.array([x, y, self.grip_z + lift])

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2)

    @classmethod
    def load(cls, path) -> "Arm":
        with open(path, encoding="utf-8") as f:
            return cls(**json.load(f))
