"""Bayesian calibration: learn the arm's errors, and choose the next measurement.

The model has five unknowns: a fixed offset on each joint, and a sag that grows with
horizontal reach. Each has a Gaussian prior ("probably a few degrees"). After every
measurement the posterior is refitted with Gauss-Newton. The next cell is the one
expected to shrink the average placement uncertainty over the whole grid the most.
"""
from __future__ import annotations

import numpy as np

from .arm import Arm, Unreachable

PARAMS = ("yaw", "shoulder", "elbow", "wrist", "sag")


def apply_errors(arm: Arm, q, theta) -> np.ndarray:
    """Where the joints really end up when told to go to q."""
    q = np.asarray(q, float)
    theta = np.asarray(theta, float)
    p = arm.fk(q + theta[:4])
    r = np.linalg.norm(p[..., :2], axis=-1)
    out = q + theta[:4]
    out[..., 1] -= theta[4] * r / arm.reach
    return out


class BayesCalibrator:
    """Suggest a cell, take a measurement, repeat.

    prior_sd: how wrong each parameter might be, in degrees.
    noise_cm: spread of one placement, ruler error included.
    """

    def __init__(self, arm: Arm, prior_sd=(5.0, 5.0, 5.0, 5.0, 4.0), noise_cm: float = 0.35):
        self.arm = arm
        self.tau = np.asarray(prior_sd, float)
        self.noise = float(noise_cm)
        self.theta = np.zeros(5)
        self.cov = np.diag(self.tau**2)
        self.records: list[dict] = []

    # ---- using the calibration ----------------------------------------
    def command(self, p, pitch: float = -90.0) -> np.ndarray:
        """Joint angles to send so that the hand really arrives at p."""

        def correct(want):
            q = want
            for _ in range(6):
                q = q + (want - apply_errors(self.arm, q, self.theta))
            return q

        return self.arm.ik(p, pitch, correct)

    def predict(self, q, theta=None) -> np.ndarray:
        return self.arm.fk(apply_errors(self.arm, q, self.theta if theta is None else theta))

    def _jac(self, q, theta) -> np.ndarray:
        h = 1e-3
        return np.stack([(self.predict(q, theta + h * e) - self.predict(q, theta - h * e)) / (2 * h) for e in np.eye(5)], -1)

    # ---- learning ------------------------------------------------------
    def tell(self, q, measured, cell: str = "") -> None:
        """Add one measurement: x, y and optionally z in cm (None or nan if not measured)."""
        m = np.array([np.nan if v is None else float(v) for v in measured])
        m = np.concatenate([m, np.full(3 - len(m), np.nan)])
        if not np.isfinite(m).any():
            raise ValueError("give at least one measured coordinate")
        self.records.append({"cell": cell, "q": [float(v) for v in q], "measured": [None if np.isnan(v) else float(v) for v in m]})
        self._fit()

    def _fit(self) -> None:
        Q = np.array([r["q"] for r in self.records])
        M = np.array([[np.nan if v is None else v for v in r["measured"]] for r in self.records])
        seen = np.isfinite(M)
        prior = np.diag(1 / self.tau**2)
        th = self.theta.copy()
        for _ in range(15):
            res = np.where(seen, M - self.predict(Q, th), 0.0)
            J = np.where(seen[..., None], self._jac(Q, th), 0.0).reshape(-1, 5)
            H = J.T @ J / self.noise**2 + prior
            step = np.linalg.solve(H, J.T @ res.ravel() / self.noise**2 - prior @ th)
            th = th + step
            if np.abs(step).max() < 1e-6:
                break
        self.theta, self.cov = th, np.linalg.inv(H)

    # ---- choosing ------------------------------------------------------
    def reachable(self) -> dict:
        """Command for every cell the arm can still reach once its errors are corrected."""
        out = {}
        for c in self.arm.grid:
            try:
                out[c] = self.command(self.arm.target(c))
            except Unreachable:
                pass
        if not out:
            raise Unreachable("no grid cell can be reached with the current calibration")
        return out

    def _grid_jac(self, cells=None) -> np.ndarray:
        return self._jac(np.stack(list((cells or self.reachable()).values())), self.theta)

    @staticmethod
    def _spread(J, cov) -> float:
        return float(np.sqrt(np.einsum("nij,jk,nik->n", J, cov, J).mean()))

    def uncertainty(self) -> float:
        """Expected placement error over the grid from what is still unknown, in cm."""
        return self._spread(self._grid_jac(), self.cov)

    def ask(self, axes=(0, 1)) -> str:
        """The most informative cell to measure next. axes: which of x, y, z you will measure."""
        cells = self.reachable()
        J, prec, best = self._grid_jac(cells), np.linalg.inv(self.cov), {}
        for c, Jc in zip(cells, J[:, list(axes)]):
            best[c] = self._spread(J, np.linalg.inv(prec + Jc.T @ Jc / self.noise**2))
        return min(best, key=best.get)
