"""Path following for a differential-drive robot (no ROS dependencies, so it is unit-tested).

Regulated pure pursuit (as in Nav2): pick the point of the path `lookahead` metres ahead of the
robot and drive along the circular arc that reaches it. In the robot frame (x forward, y left),
for a point at distance L with lateral offset y_l:

    curvature  k = 2 * y_l / L^2         w = v * k

with three regulations of the speed v:
  - adaptive lookahead: L grows with the speed (lookahead_time), so the robot looks further
    ahead when it is fast and follows tight corners when it is slow;
  - curvature: on arcs tighter than regulated_min_radius the robot slows down;
  - proximity: closer than slow_near_obstacle to an obstacle (distance field of the cost map)
    the robot slows down.

Before a command is returned its arc is simulated over the next collision_time seconds (at
least min_collision_distance) against the distance field: if the robot's body would touch an
obstacle the speed is halved, then quartered, then the robot stops (blocked = True).

If the pursued point is too far to the side (|angle| > rotate_threshold) the robot first turns
in place towards it: a differential drive can, and the robot is round, so turning in place
never touches anything.
"""

import math
from dataclasses import dataclass

import numpy as np


def normalize_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


@dataclass
class FollowerConfig:
    lookahead: float = 0.25          # m, minimum distance to the pursued point
    max_lookahead: float = 0.45      # m
    lookahead_time: float = 1.5      # s, lookahead = speed * lookahead_time (within limits)
    max_linear: float = 0.2          # m/s
    max_angular: float = 1.5         # rad/s
    min_linear: float = 0.04         # m/s, so the robot does not stall near the goal
    min_angular: float = 0.4         # rad/s, minimum turning speed in place (motor deadband)
    angular_gain: float = 2.0        # rad/s per rad of heading error, turning in place
    rotate_threshold: float = 0.8    # rad, turn in place if the pursued point is beyond this
    slowdown_distance: float = 0.3   # m, start slowing down this far from the goal
    goal_tolerance: float = 0.05     # m
    angle_tolerance: float = 0.05    # rad
    regulated_min_radius: float = 0.3   # m, slow down on tighter arcs (0 = off)
    slow_near_obstacle: float = 0.25    # m from an obstacle: slow down (0 = off)
    min_obstacle_scale: float = 0.3     # slowest fraction of max_linear near obstacles
    robot_radius: float = 0.12          # m, for the collision check
    collision_time: float = 1.0         # s of motion checked ahead (0 = no check)
    min_collision_distance: float = 0.12  # m checked ahead at least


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


def arc_poses(pose: Pose, v: float, w: float, length: float, step: float):
    """Poses (xs, ys) along the arc (v, w) from pose, every `step` m up to `length` m."""
    n = max(1, math.ceil(length / step))
    s = np.linspace(step, n * step, n) * (1.0 if v >= 0.0 else -1.0)
    if abs(v) < 1e-9:
        return np.full(n, pose.x), np.full(n, pose.y)
    k = w / v  # curvature (signed with the direction of travel)
    if abs(k) < 1e-6:
        return pose.x + s * math.cos(pose.theta), pose.y + s * math.sin(pose.theta)
    theta = pose.theta + k * s
    return (pose.x + (np.sin(theta) - math.sin(pose.theta)) / k,
            pose.y - (np.cos(theta) - math.cos(pose.theta)) / k)


def arc_collides(field, pose: Pose, v: float, w: float, length: float, robot_radius: float,
                 step: float = 0.025) -> bool:
    """True if driving the arc (v, w) for `length` m brings the robot's body onto an obstacle.

    The body touches an obstacle when the distance from its centre to the obstacle is below
    robot_radius. If the robot is already that close (it stopped next to an obstacle it just
    detected), moving is allowed only if it never gets closer and ends farther away (the
    distance field is per cell: a short move inside the same cell proves nothing).
    """
    if field is None or length <= 0.0 or abs(v) < 1e-9:
        return False
    xs, ys = arc_poses(pose, v, w, length, step)
    distances = field.distance_at(xs, ys)
    return bool(trajectory_collides(distances, float(field.distance_at(pose.x, pose.y)),
                                    robot_radius))


def trajectory_collides(distances, now: float, robot_radius: float):
    """Collision rule on the obstacle distances along a trajectory (last axis = time).

    Works on one trajectory (1-D) or many (2-D, one row each; returns a bool array)."""
    distances = np.asarray(distances)
    if now >= robot_radius:
        return np.any(distances < robot_radius, axis=-1)
    return np.any(distances < now, axis=-1) | (distances[..., -1] <= now)


class PathFollower:
    """Follows a list of world points [(x, y), ...]; keeps track of the progress along it."""

    def __init__(self, cfg: FollowerConfig):
        self.cfg = cfg
        self.path = []
        self.index = 0  # closest path point reached so far (never goes back)
        self.blocked = False  # last command was stopped by the collision check

    def set_path(self, path):
        self.path = list(path)
        self.index = 0
        self.blocked = False

    def remaining(self):
        """Path points not yet passed."""
        return self.path[self.index:]

    def distance_to_end(self, pose: Pose) -> float:
        if not self.path:
            return 0.0
        return math.hypot(self.path[-1][0] - pose.x, self.path[-1][1] - pose.y)

    def _advance(self, pose: Pose):
        """Move the progress index to the closest point within the next stretch of path.

        The stretch is limited by arc length (not by a number of points), so the progress
        cannot jump to a later part of the path that passes close to the robot (U shapes).
        """
        window = 2.0 * self.cfg.max_lookahead + 0.3
        best, best_d = self.index, math.inf
        travelled = 0.0
        for k in range(self.index, len(self.path)):
            if k > self.index:
                (ax, ay), (bx, by) = self.path[k - 1], self.path[k]
                travelled += math.hypot(bx - ax, by - ay)
                if travelled > window:
                    break
            d = math.hypot(self.path[k][0] - pose.x, self.path[k][1] - pose.y)
            if d < best_d:
                best, best_d = k, d
        self.index = best

    def lookahead_distance(self, speed: float) -> float:
        cfg = self.cfg
        return min(max(abs(speed) * cfg.lookahead_time, cfg.lookahead),
                   max(cfg.max_lookahead, cfg.lookahead))

    def lookahead_point(self, pose: Pose, lookahead: float = None):
        """First path point (from the progress index) at least `lookahead` away, else the end."""
        lookahead = self.cfg.lookahead if lookahead is None else lookahead
        self._advance(pose)
        for px, py in self.path[self.index:]:
            if math.hypot(px - pose.x, py - pose.y) >= lookahead:
                return px, py
        return self.path[-1]

    def command(self, pose: Pose, field=None, speed: float = None):
        """(v, w) to follow the path, or None once the end of the path is reached.

        field: CostField for the proximity regulation and the collision check (optional).
        speed: current forward speed (for the adaptive lookahead); default max_linear.
        """
        cfg = self.cfg
        self.blocked = False
        if not self.path or self.distance_to_end(pose) <= cfg.goal_tolerance:
            return None
        speed = cfg.max_linear if speed is None else speed
        tx, ty = self.lookahead_point(pose, self.lookahead_distance(speed))
        forward, left = to_robot_frame(pose, tx, ty)
        angle = math.atan2(left, forward)
        if abs(angle) > cfg.rotate_threshold:
            return 0.0, turn_in_place(angle, cfg)

        distance_sq = forward * forward + left * left
        curvature = 2.0 * left / distance_sq if distance_sq > 1e-9 else 0.0
        v = cfg.max_linear
        if cfg.regulated_min_radius > 0.0 and abs(curvature) > 1e-9:
            radius = 1.0 / abs(curvature)
            if radius < cfg.regulated_min_radius:
                v *= radius / cfg.regulated_min_radius
        if field is not None and cfg.slow_near_obstacle > cfg.robot_radius:
            d = float(field.distance_at(pose.x, pose.y))
            if d < cfg.slow_near_obstacle:
                scale = (d - cfg.robot_radius) / (cfg.slow_near_obstacle - cfg.robot_radius)
                v *= min(1.0, max(cfg.min_obstacle_scale, scale))
        # slow down near the goal, but never below min_linear (it must still arrive)
        approach = min(1.0, self.distance_to_end(pose) / max(cfg.slowdown_distance, 1e-9))
        v = max(cfg.min_linear, min(v, cfg.max_linear * approach))
        w = v * curvature
        if abs(w) > cfg.max_angular:   # keep the arc: slow down instead of clipping w
            v *= cfg.max_angular / abs(w)
            w = math.copysign(cfg.max_angular, w)

        if cfg.collision_time > 0.0 and field is not None:
            # the robot stops at the goal: nothing beyond it matters (a goal may be close to
            # an obstacle, as long as the body fits there)
            to_end = self.distance_to_end(pose)
            for scale in (1.0, 0.5, 0.25):
                length = min(max(v * scale * cfg.collision_time, cfg.min_collision_distance),
                             to_end)
                if not arc_collides(field, pose, v * scale, w * scale, length, cfg.robot_radius):
                    return v * scale, w * scale
            self.blocked = True
            return 0.0, 0.0
        return v, w
