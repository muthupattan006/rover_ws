import math

import pytest
from rover_hardware.kinematics import OdometryIntegrator, SkidSteerKinematics


def test_straight_line():
    k = SkidSteerKinematics(0.8, 0.1)
    left, right = k.twist_to_wheels(0.5, 0.0)
    assert left == pytest.approx(5.0) and right == pytest.approx(5.0)


def test_spin_in_place():
    k = SkidSteerKinematics(0.8, 0.1)
    left, right = k.twist_to_wheels(0.0, 1.0)
    assert left == pytest.approx(-4.0) and right == pytest.approx(4.0)


def test_roundtrip():
    k = SkidSteerKinematics(0.884, 0.083)
    for v, w in [(0.2, 0.3), (-0.1, 0.5), (0.0, -0.7)]:
        assert k.wheels_to_twist(*k.twist_to_wheels(v, w)) == pytest.approx((v, w))


def test_saturation_preserves_curvature():
    k = SkidSteerKinematics(0.8, 0.1, max_wheel_speed=2.0)
    left, right = k.twist_to_wheels(0.5, 0.5)
    assert max(abs(left), abs(right)) == pytest.approx(2.0)
    v, w = k.wheels_to_twist(left, right)
    assert w / v == pytest.approx(1.0)


def test_invalid_geometry():
    with pytest.raises(ValueError):
        SkidSteerKinematics(0.0, 0.1)


def test_odometry_circle():
    o = OdometryIntegrator()
    for _ in range(1000):  # quarter circle, radius 1 m
        o.update(math.pi / 2, math.pi / 2, 0.001)
    assert o.x == pytest.approx(1.0, abs=1e-3)
    assert o.y == pytest.approx(1.0, abs=1e-3)
    assert o.yaw == pytest.approx(math.pi / 2, abs=1e-6)
