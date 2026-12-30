import numpy as np
import pytest

from armtune import Arm, Unreachable


def test_ik_then_fk_returns_the_point():
    arm, rng, n = Arm(), np.random.default_rng(0), 0
    for _ in range(300):
        p = np.array([rng.uniform(-15, 15), rng.uniform(5, 30), rng.uniform(2, 20)])
        try:
            q = arm.ik(p)
        except Unreachable:
            continue
        n += 1
        assert np.allclose(arm.fk(q), p, atol=1e-9)
        assert arm.in_limits(q)
    assert n > 200


def test_every_default_cell_is_reachable():
    arm = Arm()
    for c in arm.grid:
        arm.ik(arm.target(c))
        arm.ik(arm.target(c, arm.clearance))


def test_far_points_are_refused():
    with pytest.raises(Unreachable):
        Arm().ik((0, 60, 5))


def test_save_and_load(tmp_path):
    a = Arm(upper=11.0)
    a.save(tmp_path / "a.json")
    b = Arm.load(tmp_path / "a.json")
    assert b.upper == 11.0 and np.allclose(b.ik(b.target("B2")), a.ik(a.target("B2")))
