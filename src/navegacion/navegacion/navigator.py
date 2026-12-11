"""Grid navigation: occupancy grid from the ultrasonic sensor (and optionally the camera), path
planning (A* or D* Lite), path following (regulated pure pursuit or DWA) and recoveries.

This is the navigation layer: it decides where to go and sends body velocities (cmd_vel) to the
control layer, which turns them into wheel speeds. It only needs the robot pose (odom).

    target / goal_pose / navigate_to ──► planner thread (A* / D* Lite) ──► plan ──► RPP / DWA ──► cmd_vel
                                              ▲                                 ▲  ▲
    ultrasonic/range ──► log-odds grid ──► cost map + distance field ──────────┘  │ odom (pose)
    localization/map_points (camera) ──┘      │ obstacle on the plan ──► replan
                                              └ blocked / no path / bump ──► recoveries

Subscribed topics:
  target            geometry_msgs/Vector3     goal relative to the robot's current pose:
                                              x forward (m), y left (m), z = heading change (rad)
                                              (absolute in odom_frame if target_relative = false)
  goal_pose         geometry_msgs/PoseStamped absolute goal in odom_frame (RViz "2D Goal Pose")
  navigation/cancel std_msgs/Empty            stop and forget the goal (and the exploration)
  navigation/explore std_msgs/Empty           explore: drive to frontiers until none is left
  odom              nav_msgs/Odometry         robot pose (from the control layer)
  ultrasonic/range  sensor_msgs/Range         front distance, +inf = no echo
  imu/acc           geometry_msgs/Vector3Stamped  linear acceleration: a spike = bump
  localization/map_points sensor_msgs/PointCloud2 camera points (if camera_obstacles)

Action server:
  navigate_to       navegacion_interfaces/NavigateTo   goal with feedback, result and cancel

Published topics:
  cmd_vel           geometry_msgs/Twist       only while navigating (zero once when it ends)
  map               nav_msgs/OccupancyGrid    occupancy grid (-1 unknown, 0 free .. 100 occupied)
  costmap           nav_msgs/OccupancyGrid    inflated costs used by the planner (100 = lethal)
  plan              nav_msgs/Path             current path
  navigation/status std_msgs/String           idle, planning, following, rotating, recovering,
                                              reached, explored, failed: <why>

The grid is in odom_frame. It starts centred on the odometry origin and, with rolling_grid,
moves with the robot. Unknown cells are considered free: the single forward sensor only sees
what is ahead, so obstacles are discovered while driving and the path is re-planned around them.
"""

import array
import math
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, Range
from std_msgs.msg import Empty, String

from navegacion.astar import as_list, astar
from navegacion.dstar_lite import DStarLite
from navegacion.dwa import DWAConfig, DWAFollower
from navegacion.exploration import choose_frontier, frontier_clusters
from navegacion.follower import (FollowerConfig, PathFollower, Pose, normalize_angle,
                                 turn_in_place)
from navegacion.grid import LETHAL, CostField, OccupancyGrid2D
from navegacion.pathutils import densify, nearest_free, smooth
from navegacion.planner_worker import PlannerWorker
from navegacion.recovery import BEHAVIOURS, Recovery, RecoveryConfig

try:  # the action is optional: without the interfaces package the topics still work
    from navegacion_interfaces.action import NavigateTo
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
except ImportError:  # pragma: no cover
    NavigateTo = None

IDLE, PLANNING, FOLLOWING, ROTATING, RECOVERING = (
    "idle", "planning", "following", "rotating", "recovering")
REACHED, FAILED, EXPLORED = "reached", "failed", "explored"
ACTIVE = (PLANNING, FOLLOWING, ROTATING, RECOVERING)


def yaw_from_quaternion(q) -> float:
    """Heading (rad) of a planar orientation quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def relative_to_world(pose: Pose, forward: float, left: float, dtheta: float):
    """A goal given relative to the robot -> (x, y, theta) in the world frame."""
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    return (pose.x + c * forward - s * left,
            pose.y + s * forward + c * left,
            normalize_angle(pose.theta + dtheta))


def stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def locked(method):
    """Run a callback holding the node lock (the action server runs in another thread)."""
    def wrapper(self, *args, **kwargs):
        with self.lock:
            return method(self, *args, **kwargs)
    wrapper.__name__ = method.__name__
    wrapper.__doc__ = method.__doc__
    return wrapper


class Navigator(Node):
    def __init__(self, **kwargs):
        super().__init__("navigator", **kwargs)
        self.lock = threading.RLock()
        p = self.declare_parameter
        rate_hz = p("rate_hz", 20.0).value
        map_publish_hz = p("map_publish_hz", 1.0).value
        self.odom_frame = p("odom_frame", "odom").value
        self.target_relative = p("target_relative", True).value
        # grid: width x height metres, origin = lower-left corner in odom_frame
        resolution = p("resolution", 0.05).value
        map_width = p("map_width", 6.0).value
        map_height = p("map_height", 6.0).value
        origin = p("map_origin", [-3.0, -3.0]).value
        self.grid = OccupancyGrid2D(
            round(map_width / resolution), round(map_height / resolution), resolution,
            origin[0], origin[1],
            log_odds_hit=p("log_odds_hit", 0.85).value,
            log_odds_miss=p("log_odds_miss", -0.4).value,
            log_odds_no_echo=p("log_odds_no_echo", -0.05).value,
            log_odds_min=p("log_odds_min", -2.0).value,
            log_odds_max=p("log_odds_max", 3.5).value,
            occupied_threshold=p("occupied_threshold", 65).value)
        self.rolling_grid = p("rolling_grid", True).value
        self.roll_margin = p("roll_margin", 1.0).value
        # planning
        self.robot_radius = p("robot_radius", 0.12).value
        self.inflation_radius = max(p("inflation_radius", 0.25).value, self.robot_radius)
        self.cost_weight = p("cost_weight", 3.0).value
        self.planner = p("planner", "astar").value
        if self.planner not in ("dstar_lite", "astar"):
            raise ValueError(f"planner must be dstar_lite or astar, not '{self.planner}'")
        self.smooth_path = p("smooth_path", True).value
        self.replan_period = p("replan_period", 1.0).value
        self.plan_timeout = p("plan_timeout", 10.0).value
        self.goal_snap_radius = p("goal_snap_radius", 0.3).value
        plan_in_background = p("plan_in_background", True).value
        # ultrasonic sensor: pose in base_link (x forward, y left, yaw) and use
        self.sonar_pose = p("sonar_pose", [0.08, 0.0, 0.0]).value
        self.sonar_max_range = p("sonar_max_range", 1.5).value
        if not (math.isfinite(self.sonar_max_range) and self.sonar_max_range > 0.0):
            raise ValueError("sonar_max_range must be a finite distance > 0")
        self.sonar_half_angle = p("sonar_half_angle", 0.13).value
        self.sonar_timeout = p("sonar_timeout", 0.5).value
        self.sonar_delay = p("sonar_delay", 0.07).value
        self.sonar_dropout_hold = p("sonar_dropout_hold", 0.6).value
        self.mapping_max_angular = p("mapping_max_angular", 1.0).value
        self.stop_distance = p("stop_distance", 0.20).value
        self.slow_distance = max(p("slow_distance", 0.50).value, self.stop_distance + 1e-3)
        self.blocked_timeout = p("blocked_timeout", 3.0).value
        # bump detection with the IMU (0 = off)
        self.bump_acceleration = p("bump_acceleration", 6.0).value
        self.max_bumps = p("max_bumps", 5).value
        # camera obstacles (triangulated points of the visual localizer)
        self.camera_obstacles = p("camera_obstacles", False).value
        self.camera_min_height = p("camera_min_height", 0.03).value
        self.camera_max_height = p("camera_max_height", 0.30).value
        self.camera_max_range = p("camera_max_range", 2.0).value
        self.camera_min_points = p("camera_min_points", 2).value
        # recoveries and exploration
        behaviours = list(p("recovery_behaviors", list(BEHAVIOURS)).value)
        for kind in behaviours:
            if kind not in BEHAVIOURS:
                raise ValueError(f"unknown recovery behaviour '{kind}'")
        self.recovery_behaviours = behaviours
        self.recovery_progress = p("recovery_progress", 0.3).value
        self.recovery_cfg = RecoveryConfig(
            backup_distance=p("backup_distance", 0.15).value,
            backup_speed=p("backup_speed", 0.06).value,
            spin_speed=p("spin_speed", 0.6).value,
            clear_radius=p("clear_radius", 1.0).value,
            wait_time=p("clear_wait_time", 1.5).value)
        self.explore_min_frontier = p("explore_min_frontier", 5).value
        self.explore_max_goals = p("explore_max_goals", 30).value
        self.no_pose_warning = p("no_pose_warning", 5.0).value
        # path following
        follower_cfg = FollowerConfig(
            lookahead=p("lookahead", 0.25).value,
            max_lookahead=p("max_lookahead", 0.45).value,
            lookahead_time=p("lookahead_time", 1.5).value,
            max_linear=p("max_linear_velocity", 0.2).value,
            max_angular=p("max_angular_velocity", 1.5).value,
            min_linear=p("min_linear_velocity", 0.04).value,
            min_angular=p("min_angular_velocity", 0.4).value,
            angular_gain=p("angular_gain", 2.0).value,
            rotate_threshold=p("rotate_threshold", 0.8).value,
            slowdown_distance=p("slowdown_distance", 0.3).value,
            goal_tolerance=p("goal_tolerance", 0.05).value,
            angle_tolerance=p("angle_tolerance", 0.05).value,
            regulated_min_radius=p("regulated_min_radius", 0.3).value,
            slow_near_obstacle=p("slow_near_obstacle", 0.25).value,
            robot_radius=self.robot_radius,
            collision_time=p("collision_time", 1.0).value,
            min_collision_distance=p("min_collision_distance", 0.12).value)
        self.controller = p("controller", "rpp").value
        if self.controller == "dwa":
            self.follower = DWAFollower(follower_cfg, DWAConfig(control_period=1.0 / rate_hz))
        elif self.controller == "rpp":
            self.follower = PathFollower(follower_cfg)
        else:
            raise ValueError(f"controller must be rpp or dwa, not '{self.controller}'")

        # state (protected by self.lock)
        self.pose = None
        self.angular_speed = 0.0
        self.pose_history = deque(maxlen=200)   # (stamp s, Pose) for the sonar delay
        self.goal = None          # (x, y, theta) in odom_frame (moved off obstacles if needed)
        self.requested_goal = None  # the goal as requested: every snap starts from it
        self.goal_id = 0          # incremented by every new goal and cancel
        self.state = IDLE
        self.reason = ""
        self.cost = None
        self.field = None
        self._update_costs()
        self.front_range = math.inf
        self.last_range_time = None
        self.last_echo = (None, math.inf)   # (time, distance) of the last finite echo
        self.blocked_since = None
        self.last_cmd = (0.0, 0.0)
        self.rotation_error = None
        self.recovery = None
        self.recovery_index = 0
        self.recovery_count = 0
        self.recovery_ref_distance = math.inf
        self.last_bump = -math.inf
        self.bump_count = 0
        self.planning_since = None
        self.last_plan_request = -math.inf
        self.plan_token = 0
        self.epoch = 0            # incremented when the grid moves (plans become stale)
        self.exploring = False
        self.explore_goals = 0
        self.explore_blacklist = []
        self.explore_cell = None
        self.start_time = time.monotonic()
        self.warned_no_pose = False
        self.warned_points_frame = False
        self.dstar = DStarLite(self.grid.width, self.grid.height, self.cost_weight)
        self.dstar_epoch = 0
        self.worker = PlannerWorker(self._plan_job, background=plan_in_background)
        if plan_in_background:
            # the planner thread holds the GIL in 5 ms slices by default: the 20 Hz loop would
            # wait for it several times per cycle. Shorter slices keep the loop responsive.
            sys.setswitchinterval(0.001)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", latched)
        self.costmap_pub = self.create_publisher(OccupancyGrid, "costmap", latched)
        self.plan_pub = self.create_publisher(Path, "plan", latched)
        self.status_pub = self.create_publisher(String, "navigation/status", latched)

        self.create_subscription(Vector3, "target", self._on_target, 10)
        self.create_subscription(PoseStamped, "goal_pose", self._on_goal_pose, 10)
        self.create_subscription(Empty, "navigation/cancel", self._on_cancel, 10)
        self.create_subscription(Empty, "navigation/explore", self._on_explore, 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(Range, "ultrasonic/range", self._on_range, 10)
        if self.bump_acceleration > 0.0:
            self.create_subscription(Vector3Stamped, "imu/acc", self._on_acc, 10)
        if self.camera_obstacles:
            self.create_subscription(PointCloud2, "localization/map_points", self._on_points, 1)

        self.action_server = None
        if NavigateTo is not None:
            self.action_server = ActionServer(
                self, NavigateTo, "navigate_to", execute_callback=self._execute_action,
                goal_callback=lambda _goal: GoalResponse.ACCEPT,
                cancel_callback=lambda _handle: CancelResponse.ACCEPT,
                callback_group=ReentrantCallbackGroup())
        else:
            self.get_logger().warning("navegacion_interfaces not found: no navigate_to action")

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.map_timer = self.create_timer(1.0 / map_publish_hz, self._publish_maps)
        self._set_state(IDLE)
        self.get_logger().info(
            f"grid {self.grid.width}x{self.grid.height} cells of {resolution} m in "
            f"{self.odom_frame}{' (rolling)' if self.rolling_grid else ''}, "
            f"robot radius {self.robot_radius} m, planner {self.planner}, "
            f"controller {self.controller}, "
            f"target {'relative to the robot' if self.target_relative else 'absolute'}")

    def destroy_node(self):
        self.worker.stop()
        if self.action_server is not None:
            self.action_server.destroy()
        return super().destroy_node()

    # --- inputs ---------------------------------------------------------------------------

    @locked
    def _on_odom(self, msg: Odometry):
        pose = Pose(msg.pose.pose.position.x, msg.pose.pose.position.y,
                    yaw_from_quaternion(msg.pose.pose.orientation))
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.theta)):
            self.get_logger().warning("odom with NaN/inf ignored", throttle_duration_sec=2.0)
            return
        self.pose = pose
        self.angular_speed = msg.twist.twist.angular.z
        stamp = stamp_seconds(msg.header.stamp)
        if stamp > 0.0:
            if self.pose_history and stamp < self.pose_history[-1][0]:
                self.pose_history.clear()   # time went backwards (bag loop, sim reset)
            self.pose_history.append((stamp, pose))

    def _pose_at(self, stamp: float):
        """Robot pose at a time (interpolated from the odometry), else the latest pose.
        None if the stamp is older than the odometry history (the reading is stale)."""
        history = self.pose_history
        if stamp <= 0.0 or len(history) < 2 or stamp >= history[-1][0]:
            return self.pose
        if stamp < history[0][0] - 0.05:
            return None
        if stamp <= history[0][0]:
            return history[0][1]
        for (t0, p0), (t1, p1) in zip(reversed(list(history)[:-1]), reversed(history)):
            if t0 <= stamp <= t1:
                a = (stamp - t0) / (t1 - t0) if t1 > t0 else 1.0
                return Pose(p0.x + a * (p1.x - p0.x), p0.y + a * (p1.y - p0.y),
                            p0.theta + a * normalize_angle(p1.theta - p0.theta))
        return self.pose

    def _sonar_origin(self, pose: Pose):
        sx, sy, syaw = self.sonar_pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        return pose.x + c * sx - s * sy, pose.y + s * sx + c * sy, pose.theta + syaw

    @locked
    def _on_range(self, msg: Range):
        """Write the reading into the grid (free along the beam, occupied at the echo)."""
        distance = msg.range
        if math.isnan(distance) or distance < 0.0:
            return
        now = time.monotonic()
        self.front_range = distance
        self.last_range_time = now
        if math.isfinite(distance):
            self.last_echo = (now, distance)
        if self.pose is None:
            return
        if abs(self.angular_speed) > self.mapping_max_angular:
            return  # the reading's direction is too uncertain while turning fast
        pose = self._pose_at(stamp_seconds(msg.header.stamp) - self.sonar_delay)
        if pose is None:
            self.get_logger().warning("stale ultrasonic reading not mapped",
                                      throttle_duration_sec=5.0)
            return
        x, y, heading = self._sonar_origin(pose)
        self.grid.update_range(x, y, heading, distance, self.sonar_half_angle,
                               self.sonar_max_range)

    @locked
    def _on_acc(self, msg: Vector3Stamped):
        """A horizontal acceleration spike while moving = the robot hit something."""
        a = math.hypot(msg.vector.x, msg.vector.y)
        now = time.monotonic()
        v = self.last_cmd[0]
        if (a < self.bump_acceleration or self.pose is None or abs(v) < 1e-3
                or self.state not in (FOLLOWING, RECOVERING) or now - self.last_bump < 1.0):
            return
        self.last_bump = now
        # the impact decelerates the robot: the contact is opposite to the acceleration
        # (an off-axis corner is marked where it is, not straight ahead)
        contact = math.atan2(-msg.vector.y, -msg.vector.x)
        if math.cos(normalize_angle(contact - self.pose.theta)) * v < 0.0:
            contact = self.pose.theta if v > 0.0 else self.pose.theta + math.pi
        reach = self.robot_radius + 0.5 * self.grid.resolution
        for offset in (-0.3, 0.0, 0.3):   # the contact point is uncertain: a short arc
            self.grid.set_occupied(self.pose.x + reach * math.cos(contact + offset),
                                   self.pose.y + reach * math.sin(contact + offset))
        self._update_costs()
        self.get_logger().warning(f"bump ({a:.1f} m/s^2): obstacle marked")
        self._publish_cmd(0.0, 0.0)
        if self.state == RECOVERING:
            self.recovery = None  # the recovery itself hit something: stop it, re-plan
            self._request_plan(urgent=True)
        else:
            self.bump_count += 1
            if self.bump_count > self.max_bumps:
                self._finish(FAILED, f"bumped {self.bump_count} times")
                return
            # backing up after a bump does not use up the recovery sequence: the contact is
            # mapped now, so the next plan goes around it (max_bumps stops a loop)
            self._start_recovery("bumped into an obstacle", kind="backup" if v > 0 else "spin")

    @locked
    def _on_points(self, msg: PointCloud2):
        """Camera points between camera_min_height and camera_max_height -> obstacles."""
        if msg.header.frame_id not in ("", self.odom_frame):
            if not self.warned_points_frame:
                self.get_logger().warning(
                    f"map_points in '{msg.header.frame_id}' ignored: navigating in "
                    f"'{self.odom_frame}'")
                self.warned_points_frame = True
            return
        from sensor_msgs_py import point_cloud2
        try:
            points = np.asarray(point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True), float).reshape(-1, 3)
        except Exception as error:  # a malformed cloud must not kill the node
            self.get_logger().warning(f"malformed map_points ignored: {error!r}",
                                      throttle_duration_sec=5.0)
            return
        if self.pose is None or len(points) == 0:
            self.grid.set_extra_obstacles([], [])
            return
        x, y, z = points[:, 0], points[:, 1], points[:, 2]
        keep = ((z >= self.camera_min_height) & (z <= self.camera_max_height)
                & (np.hypot(x - self.pose.x, y - self.pose.y) <= self.camera_max_range))
        self.grid.set_extra_obstacles(x[keep], y[keep], self.camera_min_points)

    @locked
    def _on_target(self, msg: Vector3):
        if self.pose is None:
            self.get_logger().warning("target ignored: no odom yet")
            return
        if not all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            self.get_logger().warning("target with NaN/inf ignored")
            return
        if self.target_relative:
            self._start(*relative_to_world(self.pose, msg.x, msg.y, msg.z))
        else:
            self._start(msg.x, msg.y, normalize_angle(msg.z))

    @locked
    def _on_goal_pose(self, msg: PoseStamped):
        if msg.header.frame_id not in ("", self.odom_frame):
            self.get_logger().warning(
                f"goal_pose in '{msg.header.frame_id}' ignored: it must be in '{self.odom_frame}'")
            return
        x, y = msg.pose.position.x, msg.pose.position.y
        theta = yaw_from_quaternion(msg.pose.orientation)
        if not all(math.isfinite(v) for v in (x, y, theta)):
            self.get_logger().warning("goal_pose with NaN/inf ignored")
            return
        self._start(x, y, theta)

    @locked
    def _on_cancel(self, _msg=None):
        self.exploring = False
        self.goal_id += 1
        if self.state in ACTIVE:
            self._finish(IDLE)

    @locked
    def _on_explore(self, _msg=None):
        if self.pose is None:
            self.get_logger().warning("explore ignored: no odom yet")
            return
        self.exploring = True
        self.explore_goals = 0
        self.explore_blacklist = []
        self.get_logger().info("exploring frontiers")
        self._next_frontier()

    # --- goals and planning ---------------------------------------------------------------

    def _start(self, x, y, theta, exploring=False):
        """New goal in odom_frame: plan and start following."""
        if self.pose is None:
            self.get_logger().warning("goal ignored: no odom yet")
            return False
        if not exploring:
            self.exploring = False
        theta = normalize_angle(theta)
        if (self.state in ACTIVE and self.requested_goal is not None
                and math.hypot(x - self.requested_goal[0], y - self.requested_goal[1]) < 0.02
                and abs(normalize_angle(theta - self.requested_goal[2])) < 0.02):
            return True   # the same goal again (e.g. republished): keep going
        if self.state in ACTIVE:
            self._publish_cmd(0.0, 0.0)   # preempted while moving: stop until the new plan
        self.goal_id += 1
        self.goal = (x, y, theta)
        self.requested_goal = self.goal
        self.get_logger().info(f"goal x={x:.2f} y={y:.2f} theta={math.degrees(theta):.0f}°")
        self.follower.set_path([])
        self.recovery = None
        self.recovery_index = 0
        self.recovery_count = 0
        self.recovery_ref_distance = math.inf
        self.bump_count = 0
        self.blocked_since = None
        self.rotation_error = None
        self.planning_since = None
        if not self._fit_grid(x, y):
            self._finish(FAILED, "goal outside the grid")
            return False
        self._set_state(PLANNING)
        self._request_plan(urgent=True)
        return True

    def _fit_grid(self, x, y) -> bool:
        """True if the goal is in the grid (moving a rolling grid to hold robot and goal)."""
        if self.grid.contains(x, y) and self.grid.contains(self.pose.x, self.pose.y):
            return True
        if not self.rolling_grid:
            return False
        if not self._fits(x, y):
            return False
        self._recentre((x + self.pose.x) / 2.0, (y + self.pose.y) / 2.0)
        return self.grid.contains(x, y) and self.grid.contains(self.pose.x, self.pose.y)

    def _margin(self):
        return min(self.roll_margin, 0.25 * self.grid.width * self.grid.resolution)

    def _fits(self, x, y) -> bool:
        """True if a grid centred between the robot and (x, y) holds both, roll_margin away
        from its edges (so the grid does not have to move again on the way)."""
        half_w = self.grid.width * self.grid.resolution / 2.0 - self._margin()
        half_h = self.grid.height * self.grid.resolution / 2.0 - self._margin()
        return abs(x - self.pose.x) / 2.0 <= half_w and abs(y - self.pose.y) / 2.0 <= half_h

    def _recentre(self, cx, cy):
        res = self.grid.resolution
        di = round((cx - (self.grid.origin_x + self.grid.width * res / 2.0)) / res)
        dj = round((cy - (self.grid.origin_y + self.grid.height * res / 2.0)) / res)
        if di or dj:
            self.grid.shift(di, dj)
            self.epoch += 1
            self._update_costs()
            self.get_logger().info(f"grid moved by ({di}, {dj}) cells")

    def _roll(self):
        """Keep the robot (and the goal, when it fits) away from the grid edges."""
        if not self.rolling_grid or self.pose is None:
            return
        if self.grid.contains(self.pose.x, self.pose.y, self._margin()):
            return
        cx, cy = self.pose.x, self.pose.y
        active = self.goal is not None and self.state in ACTIVE
        if active and self._fits(self.goal[0], self.goal[1]):
            cx, cy = (self.goal[0] + cx) / 2.0, (self.goal[1] + cy) / 2.0
        epoch = self.epoch
        self._recentre(cx, cy)
        if self.epoch != epoch and self.state in (PLANNING, FOLLOWING):
            self._request_plan(urgent=True)   # the plan in flight was for the old grid

    def _update_costs(self):
        distance = self.grid.distance_field(self.inflation_radius)
        self.cost = self.grid.cost_map(self.robot_radius, self.inflation_radius, distance)
        self.field = CostField(self.grid, self.cost, distance)
        self.grid.changed = False

    def _request_plan(self, urgent=False):
        """Ask the planner thread for a path from the robot to the goal."""
        now = time.monotonic()
        start = self.grid.world_to_cell(self.pose.x, self.pose.y)
        goal = self.grid.world_to_cell(self.requested_goal[0], self.requested_goal[1])
        if start is None:
            self._finish(FAILED, "robot outside the grid")
            return
        if goal is None:
            self._finish(FAILED, "goal outside the grid")
            return
        if self.state == PLANNING and self.planning_since is None:
            self.planning_since = now
        self.plan_token += 1
        self.last_plan_request = now
        self.worker.request({
            "token": self.plan_token, "goal_id": self.goal_id, "epoch": self.epoch,
            "cost": self.cost, "start": start, "goal": goal,
            "width": self.grid.width, "height": self.grid.height,
            "snap_cells": max(1, round(self.goal_snap_radius / self.grid.resolution))})
        if urgent:
            self._poll_plan()

    def _plan_job(self, request):
        """Runs in the planner thread: only touches the request and the planner state."""
        width, height = request["width"], request["height"]
        cost = as_list(request["cost"])
        goal = nearest_free(cost, width, height, request["goal"], request["snap_cells"],
                            reachable_from=request["start"])
        result = {"token": request["token"], "goal_id": request["goal_id"],
                  "epoch": request["epoch"], "cells": None, "goal_cell": goal,
                  "requested_goal": request["goal"], "error": None}
        if goal is None:
            result["error"] = "goal blocked"
            return result
        if self.planner == "dstar_lite":
            if request["epoch"] != self.dstar_epoch:
                self.dstar.reset()
                self.dstar_epoch = request["epoch"]
            cells = self.dstar.plan(request["cost"], request["start"], goal)
        else:
            cells = astar(cost, width, height, request["start"], goal, self.cost_weight)
        if cells is not None and self.smooth_path:
            cells = smooth(cost, width, height, cells)
        result["cells"] = cells
        return result

    def _poll_plan(self):
        result = self.worker.poll()
        if result is None:
            return
        if (result["goal_id"] != self.goal_id or result["epoch"] != self.epoch
                or self.state not in (PLANNING, FOLLOWING)):
            return  # stale: another goal, the grid moved, or not following any more
        latest = result["token"] == self.plan_token
        if result["cells"] is None:
            if result.get("error") and result["error"] != "goal blocked":
                self.get_logger().error(f"planner error: {result['error']}")
            if latest:
                reason = ("goal blocked by an obstacle" if result.get("error") == "goal blocked"
                          else "no path to the goal")
                self._start_recovery(reason)
            return
        cells = result["cells"]
        gx, gy = self.requested_goal[0], self.requested_goal[1]
        if result["goal_cell"] != result["requested_goal"]:
            gx, gy = self.grid.cell_to_world(*result["goal_cell"])
            if (gx, gy) != self.goal[:2]:
                self.get_logger().info(
                    f"goal moved to the nearest free cell ({gx:.2f}, {gy:.2f})")
        self.goal = (gx, gy, self.goal[2])
        points = [self.grid.cell_to_world(i, j) for i, j in cells[1:-1]]
        path = densify([(self.pose.x, self.pose.y)] + points + [(gx, gy)],
                       self.grid.resolution)
        self.follower.set_path(path)
        self._publish_plan(path)
        if self.state == PLANNING:
            self.planning_since = None
            self._set_state(FOLLOWING)

    def _path_blocked(self) -> bool:
        """True if an obstacle (with the robot radius) is now on the remaining path.

        Points near the robot are skipped: right after stopping close to an obstacle the robot
        may be inside its LETHAL margin, and the planned escape goes through it.
        """
        remaining = self.follower.remaining()
        if not remaining:
            return False
        pts = np.asarray(remaining, float)
        far = np.hypot(pts[:, 0] - self.pose.x, pts[:, 1] - self.pose.y) >= 2.0 * self.robot_radius
        if not far.any():
            return False
        return bool(np.any(self.field.cost_at(pts[far, 0], pts[far, 1]) >= LETHAL))

    # --- recoveries and exploration -------------------------------------------------------

    def _distance_to_goal(self) -> float:
        if self.goal is None or self.pose is None:
            return math.inf
        return math.hypot(self.goal[0] - self.pose.x, self.goal[1] - self.pose.y)

    def _start_recovery(self, reason, kind=None):
        """Run the next recovery behaviour, or fail when all were tried without progress."""
        distance = self._distance_to_goal()
        if self.recovery_ref_distance - distance > self.recovery_progress:
            self.recovery_index = 0  # it got closer since the last recovery: start over
        self.recovery_ref_distance = min(self.recovery_ref_distance, distance)
        if kind is None:
            if self.recovery_index >= len(self.recovery_behaviours):
                self._finish(FAILED, reason)
                return
            kind = self.recovery_behaviours[self.recovery_index]
            self.recovery_index += 1
        self.recovery_count += 1
        self.blocked_since = None
        self.planning_since = None
        self.recovery = Recovery(kind, self.recovery_cfg, self.pose, time.monotonic(),
                                 self.robot_radius)
        self._publish_cmd(0.0, 0.0)
        self._set_state(RECOVERING, f"{kind} ({reason})")

    def _next_frontier(self):
        """Start the navigation to the next frontier, or end the exploration."""
        if self.explore_goals >= self.explore_max_goals:
            self.exploring = False
            self._set_state(EXPLORED, f"{self.explore_goals} goals")
            return
        robot = self.grid.world_to_cell(self.pose.x, self.pose.y)
        clusters = frontier_clusters(self.grid.frontier_mask(), self.explore_min_frontier)
        cell = None
        if robot is not None:
            cell = choose_frontier(clusters, as_list(self.cost), self.grid.width, robot,
                                   self.explore_blacklist)
        if cell is None:
            self.exploring = False
            self._set_state(EXPLORED, f"{self.explore_goals} goals")
            return
        self.explore_goals += 1
        self.explore_cell = cell
        x, y = self.grid.cell_to_world(*cell)
        theta = math.atan2(y - self.pose.y, x - self.pose.x)
        self._start(x, y, theta, exploring=True)

    # --- control loop ---------------------------------------------------------------------

    @locked
    def _update(self):
        now = time.monotonic()
        if self.pose is None:
            if (not self.warned_no_pose and self.no_pose_warning > 0.0
                    and now - self.start_time > self.no_pose_warning):
                self.get_logger().warning(
                    f"no pose on {self.resolve_topic_name('odom')} for "
                    f"{self.no_pose_warning:.0f} s: goals are ignored (is the control or "
                    f"localization node running?)")
                self.warned_no_pose = True
            return
        if self.exploring and self.state not in ACTIVE:
            if self.state == FAILED and self.explore_cell is not None:
                self.explore_blacklist.append(self.explore_cell)
            self._next_frontier()
        if self.state not in ACTIVE:
            return

        self._roll()
        if self.grid.changed:  # an obstacle appeared or disappeared: update the cost map
            self._update_costs()
            if self.state == FOLLOWING and self._path_blocked():
                self.get_logger().info("obstacle on the path: re-planning")
                self._request_plan(urgent=True)
        if (self.state == FOLLOWING and self.replan_period > 0.0
                and now - self.last_plan_request >= self.replan_period
                and not self.worker.busy()):
            self._request_plan()   # finds shorter paths when obstacles go
        self._poll_plan()
        if self.state not in ACTIVE:
            return

        if self.state == PLANNING:
            if self.planning_since is not None and now - self.planning_since > self.plan_timeout:
                self._finish(FAILED, "planner timeout")
            return
        if self.state == RECOVERING:
            command = self.recovery.step(self.pose, now, self.field, self.grid) \
                if self.recovery is not None else None
            if command is None:
                self.recovery = None
                self._update_costs()
                self._set_state(PLANNING)
                self._request_plan(urgent=True)
                if self.state == PLANNING:
                    self._publish_cmd(0.0, 0.0)
            else:
                self._publish_cmd(*command)
            return
        if self.state == FOLLOWING:
            command = self.follower.command(self.pose, self.field, self.last_cmd[0])
            if command is None:
                self._set_state(ROTATING)
                self.rotation_error = None
            else:
                command = self._limit_front(*command, now)
                if command is None:
                    return
                if self.follower.blocked:
                    if not self._blocked(now, "path blocked by an obstacle"):
                        return
                else:
                    self.blocked_since = None if command[0] > 0.0 else self.blocked_since
                self._publish_cmd(*command)
                return

        # ROTATING: turn in place to the goal heading, if still at the goal (the pose can jump
        # with a localization correction: then drive there again)
        if self._distance_to_goal() > 3.0 * self.follower.cfg.goal_tolerance:
            self.get_logger().info("pose moved away from the goal: re-planning")
            self._set_state(PLANNING)
            self._request_plan(urgent=True)
            return
        error = normalize_angle(self.goal[2] - self.pose.theta)
        tolerance = self.follower.cfg.angle_tolerance
        overshoot = (self.rotation_error is not None and error * self.rotation_error < 0.0
                     and abs(error) <= 3.0 * tolerance)
        if abs(error) <= tolerance or overshoot:
            self._finish(REACHED)
        else:
            self.rotation_error = error
            self._publish_cmd(0.0, turn_in_place(error, self.follower.cfg))

    def _blocked(self, now, reason) -> bool:
        """The robot cannot go forward. First re-plan, then (after blocked_timeout) recover.
        Returns False if a recovery started (the caller must not publish its command)."""
        if self.blocked_since is None:
            self.blocked_since = now
            self._request_plan(urgent=True)
            return self.state == FOLLOWING
        if now - self.blocked_since > self.blocked_timeout:
            self._start_recovery(reason)
            return False
        return True

    def _front_distance(self, now) -> float:
        """Distance from the sensor to what is ahead: the sonar, or the map when it is silent.

        No echo does not mean free: an HC-SR04 gets none from objects closer than its minimum
        range or from inclined surfaces. A recent close echo is held for sonar_dropout_hold s,
        and the map's obstacles in the beam count as a virtual reading.
        """
        fresh = (self.last_range_time is not None
                 and now - self.last_range_time <= self.sonar_timeout)
        distance = self.front_range if fresh else math.inf
        echo_time, echo = self.last_echo
        if (not math.isfinite(distance) and echo_time is not None
                and now - echo_time <= self.sonar_dropout_hold and echo < self.slow_distance):
            distance = echo
        x, y, heading = self._sonar_origin(self.pose)
        virtual = self.grid.obstacle_distance(x, y, heading, self.sonar_half_angle,
                                              self.slow_distance + self.grid.resolution)
        return min(distance, virtual)

    def _limit_front(self, v, w, now):
        """Limit the forward speed with the distance ahead.

        Closer than slow_distance: slow down. Closer than stop_distance: no forward motion,
        only turning towards the path (re-planned around the obstacle the reading just wrote
        into the grid). Unless the goal is before the obstacle: then it may still approach it.
        """
        distance = self._front_distance(now)
        if v <= 0.0 or distance >= self.slow_distance:
            return v, w
        # the goal is closer than where the robot's body would touch the obstacle
        contact = distance + self.sonar_pose[0] - self.robot_radius
        # (the robot stops within goal_tolerance; the collision check guards the body)
        if self.follower.distance_to_end(self.pose) <= contact + self.follower.cfg.goal_tolerance:
            return max(self.follower.cfg.min_linear, min(v, 0.5 * v)), w
        if distance > self.stop_distance:
            scale = (distance - self.stop_distance) / (self.slow_distance - self.stop_distance)
            scale = max(scale, self.follower.cfg.min_linear / max(v, 1e-9))
            return v * min(1.0, scale), w * min(1.0, scale)
        if not self._blocked(now, f"blocked by an obstacle at {distance:.2f} m"):
            return None
        tx, ty = self.follower.lookahead_point(self.pose)
        angle = normalize_angle(math.atan2(ty - self.pose.y, tx - self.pose.x) - self.pose.theta)
        return 0.0, turn_in_place(angle, self.follower.cfg) if abs(angle) > 0.1 else 0.0

    # --- action ---------------------------------------------------------------------------

    def _execute_action(self, goal_handle):
        """navigate_to: start the goal, publish feedback until it ends."""
        request = goal_handle.request
        result = NavigateTo.Result()
        with self.lock:
            if request.frame_id not in ("", self.odom_frame):
                goal_handle.abort()
                result.message = f"frame '{request.frame_id}' is not '{self.odom_frame}'"
                return result
            values = (request.x, request.y, request.theta)
            if self.pose is None or not all(math.isfinite(v) for v in values):
                goal_handle.abort()
                result.message = "no odom yet" if self.pose is None else "NaN/inf in the goal"
                return result
            if request.relative:
                self._start(*relative_to_world(self.pose, *values))
            else:
                self._start(*values)
            goal_id = self.goal_id
        while rclpy.ok():
            with self.lock:
                if goal_handle.is_cancel_requested:
                    if self.goal_id == goal_id:
                        self._on_cancel()
                    goal_handle.canceled()
                    result.message = "canceled"
                    return result
                if self.goal_id != goal_id:
                    goal_handle.abort()
                    result.message = "preempted by another goal"
                    return result
                if self.state == REACHED:
                    goal_handle.succeed()
                    result.success, result.message = True, "reached"
                    return result
                if self.state not in ACTIVE:
                    goal_handle.abort()
                    result.message = self.reason or self.state
                    return result
                feedback = NavigateTo.Feedback()
                feedback.state = self.state
                feedback.distance_remaining = self._distance_to_goal()
                feedback.recoveries = self.recovery_count
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)
        goal_handle.abort()
        result.message = "shutdown"
        return result

    # --- outputs --------------------------------------------------------------------------

    def _set_state(self, state, reason=""):
        self.state = state
        self.reason = reason
        text = f"{state}: {reason}" if reason else state
        self.status_pub.publish(String(data=text))
        if state == FAILED:  # (rclpy needs one log call site per severity)
            self.get_logger().warning(f"navigation {text}")
        else:
            self.get_logger().info(f"navigation {text}")

    def _finish(self, state, reason=""):
        """End the navigation: stop the robot once (the control layer then times out)."""
        self._publish_cmd(0.0, 0.0)
        self.follower.set_path([])
        self.recovery = None
        self.planning_since = None
        self.blocked_since = None
        self._set_state(state, reason)

    def _publish_cmd(self, v, w):
        self.last_cmd = (float(v), float(w))
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def _publish_plan(self, path):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        for x, y in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.plan_pub.publish(msg)

    def _grid_message(self, data):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.info.resolution = float(self.grid.resolution)
        msg.info.width, msg.info.height = self.grid.width, self.grid.height
        msg.info.origin.position.x = float(self.grid.origin_x)
        msg.info.origin.position.y = float(self.grid.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array("b", np.minimum(data, 100).astype(np.int8).tobytes())
        return msg

    @locked
    def _publish_maps(self):
        self.map_pub.publish(self._grid_message(self.grid.data))
        self.costmap_pub.publish(self._grid_message(self.cost))


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.state in ACTIVE:
            node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()
