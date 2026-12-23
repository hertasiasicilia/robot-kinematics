import math

import pytest

from diffdrive.kinematics import odometry_from_ticks


def test_odometry_lurus():
    d, dtheta = odometry_from_ticks(360, 360, 360, 0.05, 0.5)
    assert d == pytest.approx(2 * math.pi * 0.05)
    assert dtheta == pytest.approx(0.0)


def test_odometry_putar_di_tempat():
    d, dtheta = odometry_from_ticks(-360, 360, 360, 0.05, 0.5)
    assert d == pytest.approx(0.0)
    assert dtheta == pytest.approx(0.4 * math.pi)