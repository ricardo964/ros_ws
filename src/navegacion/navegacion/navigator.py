"""Grid navigation: occupancy grid from the ultrasonic sensor, A* planning and path following.

This is the navigation layer: it decides where to go and sends body velocities (cmd_vel) to the
control layer, which turns them into wheel speeds. It only needs the robot pose (odom).

    target / goal_pose ──► A* on the cost map ──► path ──► pure pursuit ──► cmd_vel
                                ▲                                ▲
    ultrasonic/range ──► occupancy grid (+ inflation)            │ odom (pose)
                         │ new obstacle on the path ──► replan   │
                         └ obstacle closer than stop_distance ──► stop, turn towards the new path

Subscribed topics:
  target            geometry_msgs/Vector3     goal relative to the robot's current pose:
                                              x forward (m), y left (m), z = heading change (rad)
                                              (absolute in odom_frame if target_relative = false)
  goal_pose         geometry_msgs/PoseStamped absolute goal in odom_frame (RViz "2D Goal Pose")
  navigation/cancel std_msgs/Empty            stop and forget the goal
  odom              nav_msgs/Odometry         robot pose (from the control layer)
  ultrasonic/range  sensor_msgs/Range         front distance, +inf = no echo

Published topics:
  cmd_vel           geometry_msgs/Twist       only while navigating (zero once when it ends)
  map               nav_msgs/OccupancyGrid    occupancy grid (-1 unknown, 0 free .. 100 occupied)
  costmap           nav_msgs/OccupancyGrid    inflated costs used by A* (100 = lethal)
  plan              nav_msgs/Path             current path
  navigation/status std_msgs/String           idle, following, rotating, reached, failed: <why>

The grid is fixed in odom_frame and centred on the odometry origin (where the robot started).
Unknown cells are considered free: the single forward sensor only sees what is ahead, so
obstacles are discovered while driving and the path is re-planned around them.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String

from navegacion.astar import astar
from navegacion.follower import FollowerConfig, PathFollower, Pose, normalize_angle, turn_in_place
from navegacion.grid import LETHAL, OccupancyGrid2D

IDLE, FOLLOWING, ROTATING, REACHED, FAILED = "idle", "following", "rotating", "reached", "failed"


def yaw_from_quaternion(q) -> float:
    """Heading (rad) of a planar orientation quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def relative_to_world(pose: Pose, forward: float, left: float, dtheta: float):
    """A goal given relative to the robot -> (x, y, theta) in the world frame."""
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    return (pose.x + c * forward - s * left,
            pose.y + s * forward + c * left,
            normalize_angle(pose.theta + dtheta))


class Navigator(Node):
    def __init__(self, **kwargs):
        super().__init__("navigator", **kwargs)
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
            hit_increment=p("hit_increment", 30).value,
            miss_decrement=p("miss_decrement", 10).value,
            occupied_threshold=p("occupied_threshold", 65).value)
        # planning
        self.robot_radius = p("robot_radius", 0.12).value
        self.inflation_radius = p("inflation_radius", 0.25).value
        self.cost_weight = p("cost_weight", 3.0).value
        # ultrasonic sensor: pose in base_link (x forward, y left, yaw) and use
        self.sonar_pose = p("sonar_pose", [0.08, 0.0, 0.0]).value
        self.sonar_max_range = p("sonar_max_range", 1.5).value
        self.sonar_half_angle = p("sonar_half_angle", 0.13).value
        self.sonar_timeout = p("sonar_timeout", 0.5).value
        self.stop_distance = p("stop_distance", 0.20).value
        self.slow_distance = p("slow_distance", 0.50).value
        self.blocked_timeout = p("blocked_timeout", 5.0).value
        # path following
        self.follower = PathFollower(FollowerConfig(
            lookahead=p("lookahead", 0.25).value,
            max_linear=p("max_linear_velocity", 0.2).value,
            max_angular=p("max_angular_velocity", 1.5).value,
            min_linear=p("min_linear_velocity", 0.04).value,
            min_angular=p("min_angular_velocity", 0.4).value,
            angular_gain=p("angular_gain", 2.0).value,
            rotate_threshold=p("rotate_threshold", 0.8).value,
            slowdown_distance=p("slowdown_distance", 0.3).value,
            goal_tolerance=p("goal_tolerance", 0.05).value,
            angle_tolerance=p("angle_tolerance", 0.05).value))

        self.pose = None
        self.goal = None          # (x, y, theta) in odom_frame
        self.state = IDLE
        self.cost = self.grid.cost_map(self.robot_radius, self.inflation_radius)
        self.front_range = math.inf
        self.last_range_time = None
        self.blocked_since = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", latched)
        self.costmap_pub = self.create_publisher(OccupancyGrid, "costmap", latched)
        self.plan_pub = self.create_publisher(Path, "plan", latched)
        self.status_pub = self.create_publisher(String, "navigation/status", latched)

        self.create_subscription(Vector3, "target", self._on_target, 10)
        self.create_subscription(PoseStamped, "goal_pose", self._on_goal_pose, 10)
        self.create_subscription(Empty, "navigation/cancel", self._on_cancel, 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(Range, "ultrasonic/range", self._on_range, 10)

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.map_timer = self.create_timer(1.0 / map_publish_hz, self._publish_maps)
        self._set_state(IDLE)
        self.get_logger().info(
            f"grid {self.grid.width}x{self.grid.height} cells of {resolution} m in "
            f"{self.odom_frame}, robot radius {self.robot_radius} m, "
            f"target {'relative to the robot' if self.target_relative else 'absolute'}")

    # --- inputs ---------------------------------------------------------------------------

    def _on_odom(self, msg: Odometry):
        self.pose = Pose(msg.pose.pose.position.x, msg.pose.pose.position.y,
                         yaw_from_quaternion(msg.pose.pose.orientation))

    def _on_range(self, msg: Range):
        """Write the reading into the grid (free along the beam, occupied at the echo)."""
        self.front_range = msg.range
        self.last_range_time = time.monotonic()
        if self.pose is None:
            return
        sx, sy, syaw = self.sonar_pose
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        self.grid.update_range(self.pose.x + c * sx - s * sy, self.pose.y + s * sx + c * sy,
                               self.pose.theta + syaw, msg.range,
                               self.sonar_half_angle, self.sonar_max_range)

    def _on_target(self, msg: Vector3):
        if self.pose is None:
            self.get_logger().warning("target ignored: no odom yet")
            return
        if self.target_relative:
            self._start(*relative_to_world(self.pose, msg.x, msg.y, msg.z))
        else:
            self._start(msg.x, msg.y, normalize_angle(msg.z))

    def _on_goal_pose(self, msg: PoseStamped):
        if msg.header.frame_id not in ("", self.odom_frame):
            self.get_logger().warning(
                f"goal_pose in '{msg.header.frame_id}' ignored: it must be in '{self.odom_frame}'")
            return
        self._start(msg.pose.position.x, msg.pose.position.y,
                    yaw_from_quaternion(msg.pose.orientation))

    def _on_cancel(self, _msg):
        if self.state in (FOLLOWING, ROTATING):
            self._finish(IDLE)

    # --- planning -------------------------------------------------------------------------

    def _start(self, x, y, theta):
        """New goal in odom_frame: plan and start following."""
        if self.pose is None:
            self.get_logger().warning("goal ignored: no odom yet")
            return
        self.goal = (x, y, theta)
        self.get_logger().info(f"goal x={x:.2f} y={y:.2f} theta={math.degrees(theta):.0f}°")
        if self.grid.world_to_cell(x, y) is None:
            self._finish(FAILED, "goal outside the grid")
            return
        self.blocked_since = None
        if self._plan():
            self._set_state(FOLLOWING)

    def _plan(self) -> bool:
        """A* from the robot to the goal; on failure the navigation ends."""
        self.cost = self.grid.cost_map(self.robot_radius, self.inflation_radius)
        self.grid.changed = False
        start = self.grid.world_to_cell(self.pose.x, self.pose.y)
        goal = self.grid.world_to_cell(self.goal[0], self.goal[1])
        if start is None:
            self._finish(FAILED, "robot outside the grid")
            return False
        cells = astar(self.cost, self.grid.width, self.grid.height, start, goal, self.cost_weight)
        if cells is None:
            self._finish(FAILED, "no path to the goal")
            return False
        # cell centres, but the robot's own position first and the exact goal last
        points = [self.grid.cell_to_world(i, j) for i, j in cells[1:-1]]
        path = [(self.pose.x, self.pose.y)] + points + [(self.goal[0], self.goal[1])]
        self.follower.set_path(path)
        self._publish_plan(path)
        return True

    def _path_blocked(self) -> bool:
        """True if an obstacle (with the robot radius) is now on the remaining path.

        Points near the robot are skipped: right after stopping close to an obstacle the robot
        may be inside its LETHAL margin, and the planned escape goes through it.
        """
        skip = 2.0 * self.robot_radius
        for x, y in self.follower.remaining():
            if math.hypot(x - self.pose.x, y - self.pose.y) < skip:
                continue
            cell = self.grid.world_to_cell(x, y)
            if cell is not None and self.cost[self.grid.index(*cell)] >= LETHAL:
                return True
        return False

    # --- control loop ---------------------------------------------------------------------

    def _update(self):
        if self.pose is None or self.state not in (FOLLOWING, ROTATING):
            return
        now = time.monotonic()

        if self.grid.changed:  # an obstacle appeared or disappeared: update the cost map
            self.cost = self.grid.cost_map(self.robot_radius, self.inflation_radius)
            self.grid.changed = False
            if self.state == FOLLOWING and self._path_blocked():
                self.get_logger().info("obstacle on the path: re-planning")
                if not self._plan():
                    return

        if self.state == FOLLOWING:
            command = self.follower.command(self.pose)
            if command is None:
                self._set_state(ROTATING)
            else:
                command = self._avoid_front_obstacle(*command, now)
                if command is None:
                    return
                self._publish_cmd(*command)
                return

        # ROTATING: turn in place to the goal heading
        error = normalize_angle(self.goal[2] - self.pose.theta)
        if abs(error) <= self.follower.cfg.angle_tolerance:
            self._finish(REACHED)
        else:
            self._publish_cmd(0.0, turn_in_place(error, self.follower.cfg))

    def _avoid_front_obstacle(self, v, w, now):
        """Limit the forward speed with the ultrasonic distance.

        Closer than slow_distance: slow down. Closer than stop_distance: no forward motion,
        only turning towards the path (which was re-planned around the obstacle the reading
        just wrote into the grid). Blocked for blocked_timeout: give up.
        """
        fresh = (self.last_range_time is not None
                 and now - self.last_range_time <= self.sonar_timeout)
        distance = self.front_range if fresh else math.inf
        if v <= 0.0 or distance >= self.slow_distance:
            self.blocked_since = None
            return v, w
        if distance > self.stop_distance:
            self.blocked_since = None
            scale = (distance - self.stop_distance) / (self.slow_distance - self.stop_distance)
            scale = max(scale, self.follower.cfg.min_linear / max(v, 1e-9))
            return v * min(1.0, scale), w * min(1.0, scale)

        if self.blocked_since is None:
            self.blocked_since = now
        elif now - self.blocked_since > self.blocked_timeout:
            self._finish(FAILED, f"blocked by an obstacle at {distance:.2f} m")
            return None
        tx, ty = self.follower.lookahead_point(self.pose)
        angle = normalize_angle(math.atan2(ty - self.pose.y, tx - self.pose.x) - self.pose.theta)
        return 0.0, turn_in_place(angle, self.follower.cfg) if abs(angle) > 0.1 else 0.0

    # --- outputs --------------------------------------------------------------------------

    def _set_state(self, state, reason=""):
        self.state = state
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
        self._set_state(state, reason)

    def _publish_cmd(self, v, w):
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
            pose.pose.position.x, pose.pose.position.y = x, y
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
        msg.data = [min(v, 100) for v in data]
        return msg

    def _publish_maps(self):
        self.map_pub.publish(self._grid_message(self.grid.data))
        self.costmap_pub.publish(self._grid_message(self.cost))


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.state in (FOLLOWING, ROTATING):
            node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()
