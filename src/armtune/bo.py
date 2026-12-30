"""Bayesian optimization in plain numpy: Gaussian process, Matern 5/2, expected improvement.

Use this when all you have is one score per attempt ("how far off was it?") and no model
of the arm. If you can measure x and y, BayesCalibrator needs far fewer attempts.
"""
from __future__ import annotations

from math import erf

import numpy as np

_cdf = np.vectorize(lambda v: 0.5 * (1.0 + erf(v / 2**0.5)))


def matern52(a, b, length):
    d = np.sqrt(5.0) * np.sqrt(np.maximum(((a[:, None] - b[None]) ** 2).sum(-1), 0.0)) / length
    return (1.0 + d + d * d / 3.0) * np.exp(-d)


class BayesOpt:
    """Minimize a noisy score. Call ask() for a point to try, then tell(x, score)."""

    LENGTHS = (0.3, 0.5, 0.8, 1.3, 2.0, 3.5)
    NOISES = (1e-3, 1e-2, 5e-2, 0.2)

    def __init__(self, bounds, n_init: int = 5, seed=None):
        self.lo, self.hi = np.asarray(bounds, float).T
        self.rng = np.random.default_rng(seed)
        self.n_init = n_init
        self.X: list[np.ndarray] = []
        self.y: list[float] = []

    def tell(self, x, score: float) -> None:
        self.X.append((np.asarray(x, float) - self.lo) / (self.hi - self.lo))
        self.y.append(float(score))

    def _fit(self):
        X, y = np.array(self.X), np.array(self.y)
        self.mu, self.sd = y.mean(), y.std() or 1.0
        t = (y - self.mu) / self.sd
        best = (-np.inf,)
        for ell in self.LENGTHS:
            K = matern52(X, X, ell)
            for n in self.NOISES:
                L = np.linalg.cholesky(K + (n + 1e-8) * np.eye(len(X)))
                a = np.linalg.solve(L.T, np.linalg.solve(L, t))
                lml = -0.5 * t @ a - np.log(np.diag(L)).sum()
                if lml > best[0]:
                    best = (lml, ell, L, a)
        _, self.ell, self.L, self.alpha = best
        self.Z = X

    def predict(self, X):
        """Posterior mean and standard deviation at points given in the original units."""
        self._fit()
        m, s = self._post((np.atleast_2d(X) - self.lo) / (self.hi - self.lo))
        return m * self.sd + self.mu, s * self.sd

    def _post(self, U):
        k = matern52(U, self.Z, self.ell)
        v = np.linalg.solve(self.L, k.T)
        return k @ self.alpha, np.sqrt(np.maximum(1.0 - (v * v).sum(0), 1e-12))

    def ask(self) -> np.ndarray:
        d = len(self.lo)
        if len(self.X) < self.n_init:
            u = np.full(d, 0.5) if not self.X else self.rng.random(d)
            return self.lo + u * (self.hi - self.lo)
        self._fit()
        near = self.Z[np.argsort(self.y)[:3]]
        U = np.vstack([self.rng.random((1500, d))] + [np.clip(c + self.rng.normal(0, s, (250, d)), 0, 1) for c in near for s in (0.03, 0.12)])
        m, s = self._post(U)
        g = self._post(self.Z)[0].min() - m
        ei = g * _cdf(g / s) + s * np.exp(-0.5 * (g / s) ** 2) / np.sqrt(2 * np.pi)
        return self.lo + U[ei.argmax()] * (self.hi - self.lo)

    def best(self) -> np.ndarray:
        """The tried point with the lowest predicted score. Steadier than the luckiest single try."""
        self._fit()
        return self.lo + self.Z[self._post(self.Z)[0].argmin()] * (self.hi - self.lo)
