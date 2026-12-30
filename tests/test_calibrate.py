import numpy as np
import pytest

from armtune import Arm, BayesCalibrator, SimArm
from armtune.calibrate import apply_errors


def run(seed, n=8, **kw):
    arm = Arm()
    sim, cal = SimArm(arm, seed=seed, **kw), BayesCalibrator(arm)
    for _ in range(n):
        c = cal.ask()
        q = cal.command(arm.target(c))
        cal.tell(q, sim.place(q)[:2], c)
    return arm, sim, cal


def test_error_drops_by_at_least_half_on_average():
    before, after = zip(*[(s.table_error(a.ik), s.table_error(c.command)) for a, s, c in map(run, range(12))])
    assert np.mean(after) < 0.5 * np.mean(before)


def test_a_perfect_model_is_calibrated_almost_exactly():
    a, s, c = run(3, n=12, gain_sd=0, link_sd=0, play_sd=0, step=1e-6, ruler_sd=0)
    assert s.table_error(c.command) < 1.0


def test_command_cancels_the_known_errors():
    arm = Arm()
    cal = BayesCalibrator(arm)
    cal.theta = np.array([2.0, -3.0, 1.0, 4.0, 5.0])
    for c in arm.grid:
        t = arm.target(c)
        assert np.allclose(arm.fk(apply_errors(arm, cal.command(t), cal.theta)), t, atol=1e-6)


def test_commands_never_pass_a_servo_limit():
    """Regression: poses at a limit were clipped by the servo, and the fit ran away."""
    for seed in range(100, 106):
        arm, sim, cal = run(seed, n=30)
        assert all(arm.in_limits(cal.command(arm.target(c))) for c in arm.grid)
        assert np.abs(cal.theta).max() < 20
        assert sim.table_error(cal.command) < 6


def test_cells_out_of_reach_are_skipped():
    arm = Arm()
    arm.grid["FAR"] = (0.0, 60.0)
    cal = BayesCalibrator(arm)
    assert "FAR" not in cal.reachable() and cal.ask() != "FAR" and cal.uncertainty() > 0


def test_measuring_reduces_uncertainty():
    arm = Arm()
    cal = BayesCalibrator(arm)
    before = cal.uncertainty()
    q = cal.command(arm.target("B2"))
    cal.tell(q, arm.target("B2")[:2], "B2")
    assert cal.uncertainty() < before


def test_height_is_optional_and_empty_is_refused():
    arm = Arm()
    cal = BayesCalibrator(arm)
    q = arm.ik(arm.target("B2"))
    cal.tell(q, (0, 19, 6.5))
    cal.tell(q, (0, 19))
    cal.tell(q, (None, 19, None))
    with pytest.raises(ValueError):
        cal.tell(q, (None, None))
