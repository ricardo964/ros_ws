"""Path following for a differential-drive robot: pure pursuit plus rotation in place
(no ROS dependencies, so it is unit-tested).

Pure pursuit: pick the point of the path `lookahead` metres ahead of the robot and drive along
the circular arc that reaches it. In the robot frame (x forward, y left), for a point at
distance L with lateral offset y_l:

    curvature  k = 2 * y_l / L^2         w = v * k

If that point is too far to the side (|angle| > rotate_threshold) the robot first turns in
place towards it: a differential drive can, and it avoids wide arcs through obstacles.
"""

import math
from dataclasses import dataclass


def normalize_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


@dataclass
class FollowerConfig:
    lookahead: float = 0.25          # m, distance to the pursued point
    max_linear: float = 0.2          # m/s
    max_angular: float = 1.5         # rad/s
    min_linear: float = 0.04         # m/s, so the robot does not stall near the goal
    min_angular: float = 0.4         # rad/s, minimum turning speed in place (motor deadband)
    angular_gain: float = 2.0        # rad/s per rad of heading error, turning in place
    rotate_threshold: float = 0.8    # rad, turn in place if the pursued point is beyond this
    slowdown_distance: float = 0.3   # m, start slowing down this far from the goal
    goal_tolerance: float = 0.05     # m
    angle_tolerance: float = 0.05    # rad


@dataclass
class Pose:
    x: float
    y: float
    theta: float


def to_robot_frame(pose: Pose, x: float, y: float):
    """World point -> (forward, left) coordinates relative to the robot."""
    dx, dy = x - pose.x, y - pose.y
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    return c * dx + s * dy, -s * dx + c * dy


def turn_in_place(heading_error: float, cfg: FollowerConfig) -> float:
    """Angular velocity to reduce a heading error by turning in place."""
    w = clamp(cfg.angular_gain * heading_error, cfg.max_angular)
    if 0.0 < abs(w) < cfg.min_angular:
        w = math.copysign(cfg.min_angular, w)
    return w


class PathFollower:
    """Follows a list of world points [(x, y), ...]; keeps track of the progress along it."""

    def __init__(self, cfg: FollowerConfig):
        self.cfg = cfg
        self.path = []
        self.index = 0  # closest path point reached so far (never goes back)

    def set_path(self, path):
        self.path = list(path)
        self.index = 0

    def remaining(self):
        """Path points not yet passed."""
        return self.path[self.index:]

    def distance_to_end(self, pose: Pose) -> float:
        if not self.path:
            return 0.0
        return math.hypot(self.path[-1][0] - pose.x, self.path[-1][1] - pose.y)

    def _advance(self, pose: Pose):
        """Move the progress index to the closest point within the next few metres."""
        window = self.path[self.index:self.index + 40]
        distances = [math.hypot(px - pose.x, py - pose.y) for px, py in window]
        if distances:
            self.index += distances.index(min(distances))

    def lookahead_point(self, pose: Pose):
        """First path point (from the progress index) at least `lookahead` away, else the end."""
        self._advance(pose)
        for px, py in self.path[self.index:]:
            if math.hypot(px - pose.x, py - pose.y) >= self.cfg.lookahead:
                return px, py
        return self.path[-1]

    def command(self, pose: Pose):
        """(v, w) to follow the path, or None once the end of the path is reached."""
        cfg = self.cfg
        if not self.path or self.distance_to_end(pose) <= cfg.goal_tolerance:
            return None
        tx, ty = self.lookahead_point(pose)
        forward, left = to_robot_frame(pose, tx, ty)
        angle = math.atan2(left, forward)
        if abs(angle) > cfg.rotate_threshold:
            return 0.0, turn_in_place(angle, cfg)

        # slow down near the goal, but never below min_linear (it must still arrive)
        approach = min(1.0, self.distance_to_end(pose) / cfg.slowdown_distance)
        v = max(cfg.min_linear, cfg.max_linear * approach)
        distance_sq = forward * forward + left * left
        curvature = 2.0 * left / distance_sq if distance_sq > 1e-9 else 0.0
        w = v * curvature
        if abs(w) > cfg.max_angular:   # keep the arc: slow down instead of clipping w
            v *= cfg.max_angular / abs(w)
            w = math.copysign(cfg.max_angular, w)
        return v, w
