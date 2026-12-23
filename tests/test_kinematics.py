import math

import pytest

from diffdrive.kinematics import forward, integrate_pose, inverse, saturate

L = 0.5


def test_maju_lurus():
    v, w = forward(1.0, 1.0, L)

    assert v == pytest.approx(1.0)
    assert w == pytest.approx(0.0)


def test_putar_di_tempat():
    v, w = forward(-0.5, 0.5, L)

    assert v == pytest.approx(0.0)
    assert w == pytest.approx(2.0)


def test_integrasi_seperempat_lingkaran():
    x, y, theta = integrate_pose(
        0.0, 0.0, 0.0,
        1.0, math.pi / 2.0, 1.0
    )

    assert x == pytest.approx(1.0)
    assert y == pytest.approx(0.0)
    assert theta == pytest.approx(math.pi / 2.0)


def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)
    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)


def test_saturasi_batas_negatif():
    vl, vr = saturate(-1.0, -0.5, 0.8)
    assert vl == pytest.approx(-0.8)
    assert vr == pytest.approx(-0.4)
    

def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)
    assert (v, w) == (pytest.approx(0.4), pytest.approx(0.8))
