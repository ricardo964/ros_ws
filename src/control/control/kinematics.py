"""Differential-drive kinematics and odometry (no ROS or GPIO dependencies, so it is unit-tested).

Conventions (REP 103): x forward, y left, z up; angles in rad, counter-clockwise positive.
Wheel angular velocities are signed: > 0 drives the robot forward.

    r = wheel radius, L = wheel separation (distance between the wheel contact points)

Inverse kinematics (body velocity -> wheels):
    w_left  = (v - w * L / 2) / r
    w_right = (v + w * L / 2) / r

Forward kinematics (wheels -> body velocity):
    v = r * (w_right + w_left) / 2
    w = r * (w_right - w_left) / L
"""

import math
from dataclasses import dataclass


def normalize_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class DiffDriveKinematics:
    """Geometry of a differential-drive robot.

    wheel_radius: m. wheel_separation: m, between the two wheel contact points.
    """

    wheel_radius: float
    wheel_separation: float

    def __post_init__(self):
        if self.wheel_radius <= 0.0 or self.wheel_separation <= 0.0:
            raise ValueError("wheel_radius and wheel_separation must be > 0")

    def inverse(self, linear: float, angular: float):
        """Body velocity (v m/s, w rad/s) -> wheel angular velocities (left, right) in rad/s."""
        half = angular * self.wheel_separation / 2.0
        return ((linear - half) / self.wheel_radius,
                (linear + half) / self.wheel_radius)

    def forward(self, wheel_left: float, wheel_right: float):
        """Wheel angular velocities (rad/s) -> body velocity (v m/s, w rad/s)."""
        linear = self.wheel_radius * (wheel_right + wheel_left) / 2.0
        angular = self.wheel_radius * (wheel_right - wheel_left) / self.wheel_separation
        return linear, angular


def limit_wheel_speeds(wheel_left: float, wheel_right: float, max_speed: float):
    """Scale both wheel speeds by the same factor so neither exceeds max_speed (rad/s).

    Scaling both keeps the ratio between them, so the robot follows the same curve
    (same curvature w / v) just slower, instead of clipping one wheel and turning differently.
    max_speed <= 0 disables the limit.
    """
    largest = max(abs(wheel_left), abs(wheel_right))
    if max_speed <= 0.0 or largest <= max_speed:
        return wheel_left, wheel_right
    scale = max_speed / largest
    return wheel_left * scale, wheel_right * scale


def rate_limit(target: float, current: float, max_rate: float, dt: float) -> float:
    """Move current towards target by at most max_rate * dt (max_rate <= 0 disables it)."""
    if max_rate <= 0.0:
        return target
    if dt <= 0.0:
        return current
    step = max_rate * dt
    return current + max(-step, min(step, target - current))


@dataclass
class Pose2D:
    """Planar pose: position (m) and heading theta (rad, in [-pi, pi))."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


class Odometry:
    """Dead-reckoning: integrates the robot's planar pose from wheel speeds over each dt.

    Per step, with the travelled distance ds = v * dt and heading change dtheta:
        x     += ds * cos(theta + dtheta / 2)
        y     += ds * sin(theta + dtheta / 2)
        theta += dtheta
    (midpoint / 2nd-order Runge-Kutta: the robot is assumed to move along an arc, which is
    more accurate than using the heading at the start of the step).

    The heading change can come from the wheels (dtheta = w * dt) or from an external
    yaw rate, e.g. the IMU gyroscope: wheels slip when turning, a gyro does not.
    """

    def __init__(self, kinematics: DiffDriveKinematics):
        self.kinematics = kinematics
        self.pose = Pose2D()
        self.linear = 0.0   # last body linear velocity, m/s
        self.angular = 0.0  # last body angular velocity, rad/s

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        """Set the pose (and clear the velocities)."""
        self.pose = Pose2D(x, y, normalize_angle(theta))
        self.linear = 0.0
        self.angular = 0.0

    def update(self, wheel_left: float, wheel_right: float, dt: float, yaw_rate=None) -> Pose2D:
        """Advance the pose by one step.

        wheel_left, wheel_right: signed wheel angular velocities in rad/s.
        dt: step duration in s (non-positive steps are ignored).
        yaw_rate: optional measured yaw rate in rad/s (e.g. gyro z); if None the wheels are used.
        """
        linear, wheel_angular = self.kinematics.forward(wheel_left, wheel_right)
        return self.update_body(linear, wheel_angular if yaw_rate is None else yaw_rate, dt)

    def update_body(self, linear: float, angular: float, dt: float, dtheta=None) -> Pose2D:
        """Advance the pose from body velocities (no wheel speeds needed).

        linear: m/s (e.g. the commanded speed when there are no encoders).
        angular: rad/s, reported as the current angular velocity.
        dtheta: optional measured heading change over this step in rad (e.g. the change of the
                IMU yaw); if None, angular * dt is used.
        """
        if dt <= 0.0:
            return self.pose
        ds = linear * dt
        if dtheta is None:
            dtheta = angular * dt
        heading = self.pose.theta + dtheta / 2.0
        self.pose = Pose2D(self.pose.x + ds * math.cos(heading),
                           self.pose.y + ds * math.sin(heading),
                           normalize_angle(self.pose.theta + dtheta))
        self.linear, self.angular = linear, angular
        return self.pose
