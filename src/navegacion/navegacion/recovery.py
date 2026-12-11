"""Recovery behaviours (no ROS dependencies): what the robot does when it cannot go on.

Instead of failing at the first obstacle that blocks it, the navigator runs these in order,
re-planning after each one, and only fails when all of them were tried without progress:

  backup  drive backwards backup_distance (if the grid behind is free: the sensor does not
          see behind, so it only trusts what it mapped before) — gets out of a dead end
          and gives the sonar room to see the obstacle again
  spin    turn in place spin_angle while the sonar keeps mapping: sees the sides
  clear   forget the weakly occupied cells around the robot (likely false echoes) and wait
          wait_time for the sensor to confirm or discard them
"""

import math
from dataclasses import dataclass

from navegacion.follower import Pose, arc_collides, normalize_angle

BEHAVIOURS = ("backup", "spin", "clear")


@dataclass
class RecoveryConfig:
    backup_distance: float = 0.15   # m
    backup_speed: float = 0.06      # m/s
    spin_angle: float = 2.0 * math.pi
    spin_speed: float = 0.6         # rad/s (slow: the sonar maps while turning)
    clear_radius: float = 1.0       # m
    wait_time: float = 1.5          # s
    timeout: float = 15.0           # s, any behaviour stops after this


class Recovery:
    """One behaviour in progress. step() returns (v, w), or None when it is done."""

    def __init__(self, kind: str, cfg: RecoveryConfig, pose: Pose, now: float,
                 robot_radius: float):
        if kind not in BEHAVIOURS:
            raise ValueError(f"unknown recovery behaviour '{kind}'")
        self.kind, self.cfg = kind, cfg
        self.start_pose, self.start_time = pose, now
        self.robot_radius = robot_radius
        self.turned = 0.0
        self.last_theta = pose.theta
        self.cleared = False

    def step(self, pose: Pose, now: float, field=None, grid=None):
        cfg = self.cfg
        if now - self.start_time > cfg.timeout:
            return None
        if self.kind == "backup":
            moved = math.hypot(pose.x - self.start_pose.x, pose.y - self.start_pose.y)
            if moved >= cfg.backup_distance:
                return None
            if arc_collides(field, pose, -cfg.backup_speed, 0.0,
                            max(0.05, cfg.backup_distance - moved), self.robot_radius):
                return None
            return -cfg.backup_speed, 0.0
        if self.kind == "spin":
            self.turned += abs(normalize_angle(pose.theta - self.last_theta))
            self.last_theta = pose.theta
            if self.turned >= cfg.spin_angle:
                return None
            return 0.0, cfg.spin_speed
        # clear
        if not self.cleared:
            if grid is not None:
                grid.forget_uncertain(pose.x, pose.y, cfg.clear_radius)
            self.cleared = True
        if now - self.start_time >= cfg.wait_time:
            return None
        return 0.0, 0.0
