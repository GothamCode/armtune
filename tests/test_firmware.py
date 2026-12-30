"""Compile the firmware's math on this computer and compare it with Python."""
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from armtune import Arm, BayesCalibrator, Unreachable
from armtune.cli import write_header

FW = Path(__file__).parents[1] / "firmware" / "armtune_firmware"
CXX = shutil.which("g++") or shutil.which("clang++")
MAIN = """
#include <cstdio>
#include "arm_math.h"
int main() { float x, y, z, s[4]; while (scanf("%f %f %f", &x, &y, &z) == 3) {
  if (arm::solve(x, y, z, -90, s)) printf("%f %f %f %f\\n", s[0], s[1], s[2], s[3]); else printf("nan nan nan nan\\n"); } }
"""


def expected(arm, cal, p):
    try:
        return arm.to_servo(cal.command(p))
    except Unreachable:
        return np.full(4, np.nan)


@pytest.mark.skipif(not CXX, reason="needs a C++ compiler")
def test_firmware_agrees_with_python(tmp_path):
    arm = Arm()
    cal = BayesCalibrator(arm)
    cal.theta = np.array([2.0, -3.0, 1.0, 4.0, 5.0])
    shutil.copy(FW / "arm_math.h", tmp_path)
    write_header(arm, cal, tmp_path / "calibration.h")
    (tmp_path / "main.cpp").write_text(MAIN)
    subprocess.run([CXX, "-std=c++11", "-Wall", "-Werror", "main.cpp", "-o", "m"], cwd=tmp_path, check=True)
    pts = [arm.target(c, h) for c in arm.grid for h in (0.0, 3.0, arm.clearance)] + [np.array([0.0, 60.0, 5.0])]
    out = subprocess.run([str(tmp_path / "m")], input="\n".join(" ".join(map(str, p)) for p in pts), text=True, capture_output=True, check=True)
    got = np.array([[float(v) for v in ln.split()] for ln in out.stdout.splitlines()])
    want = np.array([expected(arm, cal, p) for p in pts])
    assert np.isfinite(want).all(1).sum() > 20 and np.isnan(want).any()
    assert np.allclose(got, want, atol=0.05, equal_nan=True)


def test_shipped_header_matches_the_default_arm(tmp_path):
    write_header(Arm(), BayesCalibrator(Arm()), tmp_path / "c.h")
    assert (tmp_path / "c.h").read_text() == (FW / "calibration.h").read_text()
