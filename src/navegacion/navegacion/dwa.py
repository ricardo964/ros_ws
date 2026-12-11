"""Dynamic Window Approach (Fox, Burgard & Thrun, 1997) as an alternative local controller
(no ROS dependencies).

Each cycle samples the velocities (v, w) reachable within one control period from the current
ones (the dynamic window), simulates each arc for sim_time seconds and discards those whose
body would touch an obstacle (distance field of the cost map). The rest are scored:

    score = path_weight  * (1 - distance from the arc's end to the path / sim length)
          + goal_weight  * (1 - distance from the arc's end to the pursued point / sim length)
          + clearance_weight * min(clearance along the arc, clearance_cap) / clearance_cap
          + speed_weight * v / max_linear

Unlike pure pursuit, it steers away from obstacles that appear next to the path before the
global planner re-plans. All the arcs are evaluated at once with numpy.
"""

import math
from dataclasses import dataclass

import numpy as np

from navegacion.follower import (FollowerConfig, PathFollower, Pose, to_robot_frame,
                                 trajectory_collides, turn_in_place)


@dataclass
class DWAConfig:
    sim_time: float = 1.5          # s simulated per arc
    sim_steps: int = 10
    linear_samples: int = 7
    angular_samples: int = 21
    linear_acceleration: float = 0.6   # m/s^2
    angular_acceleration: float = 4.0  # rad/s^2
    control_period: float = 0.05       # s (1 / rate_hz)
    path_weight: float = 1.0
    goal_weight: float = 1.5
    clearance_weight: float = 0.4
    speed_weight: float = 0.4
    clearance_cap: float = 0.3         # m


class DWAFollower(PathFollower):
    """Same interface as PathFollower (set_path, command...), with DWA as local planner."""

    def __init__(self, cfg: FollowerConfig, dwa: DWAConfig):
        super().__init__(cfg)
        self.dwa = dwa
        self.v = 0.0
        self.w = 0.0

    def set_path(self, path):
        super().set_path(path)

    def command(self, pose: Pose, field=None, speed: float = None):
        cfg, d = self.cfg, self.dwa
        self.blocked = False
        if not self.path or self.distance_to_end(pose) <= cfg.goal_tolerance:
            self.v = self.w = 0.0
            return None
        lookahead = max(cfg.lookahead, cfg.max_linear * d.sim_time)
        self._advance(pose)
        path = np.asarray(self.remaining() or self.path[-1:], float)
        if field is not None:
            # path points the body cannot reach (an obstacle the global plan does not know
            # yet) neither attract the robot nor serve as target: it goes around them
            clear = field.distance_at(path[:, 0], path[:, 1]) >= cfg.robot_radius
            clear[-1] = True
            path = path[clear]
        far = np.hypot(path[:, 0] - pose.x, path[:, 1] - pose.y) >= lookahead
        tx, ty = path[int(np.argmax(far))] if far.any() else path[-1]
        forward, left = to_robot_frame(pose, tx, ty)
        angle = math.atan2(left, forward)
        if abs(angle) > cfg.rotate_threshold:
            self.v, self.w = 0.0, turn_in_place(angle, cfg)
            return self.v, self.w

        v_now = self.v if speed is None else max(0.0, speed)
        dv = d.linear_acceleration * d.control_period
        dw = d.angular_acceleration * d.control_period
        approach = min(1.0, self.distance_to_end(pose) / max(cfg.slowdown_distance, 1e-9))
        v_max = max(cfg.min_linear, cfg.max_linear * approach)
        # moving samples never creep below min_linear (motor deadband); 0 = stop and turn
        low = min(v_max, max(cfg.min_linear, v_now - dv))
        vs = np.unique(np.append(np.linspace(low, max(low, min(v_max, v_now + dv)),
                                             d.linear_samples), 0.0))
        ws = np.linspace(max(-cfg.max_angular, self.w - dw), min(cfg.max_angular, self.w + dw),
                         d.angular_samples)
        V, W = np.meshgrid(vs, ws)
        V, W = V.ravel(), W.ravel()

        # simulate all arcs: (n, steps)
        t = np.linspace(d.sim_time / d.sim_steps, d.sim_time, d.sim_steps)
        theta = pose.theta + W[:, None] * t[None, :]
        small = np.abs(W) < 1e-6
        safe_w = np.where(small, 1.0, W)
        xs = np.where(small[:, None],
                      pose.x + V[:, None] * t[None, :] * math.cos(pose.theta),
                      pose.x + (V / safe_w)[:, None] * (np.sin(theta) - math.sin(pose.theta)))
        ys = np.where(small[:, None],
                      pose.y + V[:, None] * t[None, :] * math.sin(pose.theta),
                      pose.y - (V / safe_w)[:, None] * (np.cos(theta) - math.cos(pose.theta)))

        if field is not None:
            dist = field.distance_at(xs, ys)
            # beyond the goal the robot will have stopped: those samples do not count
            beyond = V[:, None] * t[None, :] > self.distance_to_end(pose)
            dist = np.where(beyond, np.inf, dist)
            dist[:, 0] = np.where(beyond[:, 0], field.distance_at(pose.x, pose.y), dist[:, 0])
            clearance = dist.min(axis=1)
            now = float(field.distance_at(pose.x, pose.y))
            ok = ~trajectory_collides(dist, now, cfg.robot_radius) | (V < 1e-9)
        else:
            clearance = np.full(len(V), np.inf)
            ok = np.ones(len(V), bool)
        if not ok.any():
            self.blocked = True
            self.v = self.w = 0.0
            return 0.0, 0.0

        scale = max(cfg.max_linear * d.sim_time, 1e-3)
        end_x, end_y = xs[:, -1], ys[:, -1]
        to_path = np.min(np.hypot(end_x[:, None] - path[None, :, 0],
                                  end_y[:, None] - path[None, :, 1]), axis=1)
        to_goal = np.hypot(end_x - tx, end_y - ty)
        score = (d.path_weight * (1.0 - to_path / scale)
                 + d.goal_weight * (1.0 - to_goal / scale)
                 + d.clearance_weight * np.minimum(clearance, d.clearance_cap) / d.clearance_cap
                 + d.speed_weight * V / max(cfg.max_linear, 1e-9))
        moving = V > 1e-9
        score = np.where(ok, score, -np.inf)
        if np.any(ok & moving):   # standing still only if every moving arc collides
            score = np.where(moving, score, -np.inf)
        else:
            self.blocked = True
        best = int(np.argmax(score))
        self.v, self.w = float(V[best]), float(W[best])
        return self.v, self.w
