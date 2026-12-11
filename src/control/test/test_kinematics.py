"""Differential-drive kinematics and odometry with the robot's geometry (r = 0.03 m, L = 0.17 m)."""

import math

import pytest

from control.kinematics import (DiffDriveKinematics, Odometry, limit_wheel_speeds,
                                normalize_angle, rate_limit)

R, L = 0.03, 0.17
KIN = DiffDriveKinematics(R, L)


def test_invalid_geometry():
    with pytest.raises(ValueError):
        DiffDriveKinematics(0.0, L)


def test_straight_line():
    left, right = KIN.inverse(0.3, 0.0)
    assert left == pytest.approx(10.0) and right == pytest.approx(10.0)  # 0.3 / 0.03


def test_spin_in_place():
    left, right = KIN.inverse(0.0, 2.0)
    # each wheel moves at w * L / 2 = 0.17 m/s, in opposite directions
    assert left == pytest.approx(-0.17 / R) and right == pytest.approx(0.17 / R)


@pytest.mark.parametrize("v, w", [(0.3, 0.0), (0.0, 2.0), (0.2, -1.5), (-0.1, 0.7)])
def test_forward_inverts_inverse(v, w):
    assert KIN.forward(*KIN.inverse(v, w)) == pytest.approx((v, w))


def test_limit_wheel_speeds_keeps_curvature():
    left, right = limit_wheel_speeds(10.0, 30.0, 15.0)
    assert (left, right) == pytest.approx((5.0, 15.0))
    assert limit_wheel_speeds(10.0, -12.0, 15.0) == (10.0, -12.0)  # within limit
    assert limit_wheel_speeds(10.0, 30.0, 0.0) == (10.0, 30.0)     # disabled


def test_rate_limit():
    assert rate_limit(10.0, 0.0, 40.0, 0.02) == pytest.approx(0.8)
    assert rate_limit(-10.0, 0.0, 40.0, 0.02) == pytest.approx(-0.8)
    assert rate_limit(0.5, 0.0, 40.0, 0.02) == 0.5   # reached within the step
    assert rate_limit(10.0, 0.0, 0.0, 0.02) == 10.0  # disabled
    assert rate_limit(10.0, 3.0, 40.0, 0.0) == 3.0   # no time elapsed


def test_normalize_angle():
    assert normalize_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert normalize_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)


def run(odometry, left, right, seconds, dt=0.02, yaw_rate=None):
    for _ in range(round(seconds / dt)):
        odometry.update(left, right, dt, yaw_rate)
    return odometry.pose


def test_odometry_straight():
    pose = run(Odometry(KIN), 10.0, 10.0, 2.0)  # 0.3 m/s for 2 s
    assert (pose.x, pose.y, pose.theta) == pytest.approx((0.6, 0.0, 0.0), abs=1e-9)


def test_odometry_spin_in_place():
    left, right = KIN.inverse(0.0, math.pi / 2)
    pose = run(Odometry(KIN), left, right, 1.0)  # quarter turn
    assert (pose.x, pose.y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert pose.theta == pytest.approx(math.pi / 2)


def test_odometry_circle_matches_arc():
    """v = 0.2 m/s, w = 1 rad/s -> circle of radius 0.2 m centred at (0, 0.2)."""
    left, right = KIN.inverse(0.2, 1.0)
    pose = run(Odometry(KIN), left, right, math.pi / 2, dt=math.pi / 200)  # quarter circle
    # the midpoint rule moves along the chord with the arc's length: error ~ dtheta^2 per step
    assert (pose.x, pose.y) == pytest.approx((0.2, 0.2), abs=1e-4)
    assert pose.theta == pytest.approx(math.pi / 2, abs=1e-9)


def test_odometry_uses_external_yaw_rate():
    """Wheels say straight (e.g. a wheel slips), the gyro says turning: the gyro wins."""
    odometry = Odometry(KIN)
    run(odometry, 10.0, 10.0, 1.0, yaw_rate=0.5)
    assert odometry.pose.theta == pytest.approx(0.5)
    assert odometry.angular == 0.5 and odometry.linear == pytest.approx(0.3)


def test_odometry_reset_and_bad_dt():
    odometry = Odometry(KIN)
    odometry.reset(1.0, 2.0, 4.0)
    assert odometry.pose.theta == pytest.approx(4.0 - 2 * math.pi)
    odometry.update(10.0, 10.0, 0.0)
    assert (odometry.pose.x, odometry.pose.y) == (1.0, 2.0)


def test_odometry_update_body_with_measured_heading_change():
    """No encoders: commanded speed for the position, IMU heading change for the angle."""
    odometry = Odometry(KIN)
    for _ in range(50):
        odometry.update_body(0.2, 0.0, 0.02, dtheta=0.01)   # cmd says straight, IMU says turning
    assert odometry.pose.theta == pytest.approx(0.5)
    # 0.2 m along an arc that turns 0.5 rad: chord = 2 * (0.2 / 0.5) * sin(0.25)
    assert math.hypot(odometry.pose.x, odometry.pose.y) == pytest.approx(0.8 * math.sin(0.25), abs=1e-4)
    assert odometry.pose.y > 0.0
