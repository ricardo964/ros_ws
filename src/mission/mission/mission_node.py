"""mission_node: runs .aru missions and turns ArUco measurements into navigation set-points.

Subscribed:
  mission/source    robot_interfaces/MissionSource        a whole .aru program as text (what
                                                          aru_repl sends); reliable,
                                                          transient_local
  mission/control   std_msgs/String                       start | pause | resume | stop | estop |
                                                          load <path> (a file on the robot)
  nav/state         robot_interfaces/NavState
  aruco/detections  robot_interfaces/ArucoDetectionArray
Published:
  nav/command       robot_interfaces/NavCommand           every tick (feeds navigation's watchdog)
  nav/control       std_msgs/String                       start_mission | start | pause | halt |
                                                          estop | reset
  mission/status    robot_interfaces/MissionStatus
  mission/load_result robot_interfaces/MissionLoadResult  answer to every mission/source and load

All the logic lives in MissionVM (vm.py) and the compiler (dsl/); this file adapts ROS.
"""

import math
import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_interfaces.msg import (ArucoDetectionArray, MissionLoadResult, MissionSource,
                                  MissionStatus, NavCommand, NavState)
from std_msgs.msg import String

from mission.dsl.compiler import CompileConfig, compile_source
from mission.dsl.parser import MissionError
from mission.vm import Detection, MissionVM, NavFeedback, VmParams


# mission/source keeps the last program for late joiners: a mission_node that starts (or
# restarts) after the sender published still gets it. It is only loaded, never started.
SOURCE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
LOAD_RESULT_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


def stamp_to_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class MissionNode(Node):
    def __init__(self, **kwargs):
        super().__init__("mission_node", **kwargs)

        def p(name, default):
            return self.declare_parameter(name, default).value

        marker_size = float(p("marker_size_m", 0.193))
        self.vm_params = VmParams(
            v_min=float(p("v_min", 0.15)), v_max=float(p("v_max", 0.5)),
            approach_gain=float(p("approach_gain", 1.0)),
            stop_hysteresis_m=float(p("stop_hysteresis_m", 0.02)),
            arrived_detections=int(p("arrived_detections", 3)),
            align_tol_rad=math.radians(float(p("align_tol_deg", 5.0))),
            lost_timeout_s=float(p("lost_timeout_s", 1.0)),
            search_timeout_s=float(p("search_timeout_s", 30.0)),
            search_sweep_rad=math.radians(float(p("search_sweep_deg", 45.0))),
            blocked_timeout_s=float(p("blocked_timeout_s", 30.0)),
            start_timeout_s=float(p("start_timeout_s", 3.0)),
            marker_size_m=marker_size)
        self.compile_config = CompileConfig(
            default_tol_deg=float(p("default_landmark_tol_deg", 30.0)),
            default_stop_tol_m=float(p("stop_tol_m", 0.10)),
            marker_size_m=marker_size,
            obstacle_release_distance_m=float(p("obstacle_release_distance_m", 0.20)),
            camera_to_ultrasonic_offset_m=float(p("camera_to_ultrasonic_offset_m", 0.0)),
            stop_safety_margin_m=float(p("stop_safety_margin_m", 0.05)),
            camera_fy_px=float(p("camera_fy_px", 724.15)),
            image_height_px=int(p("image_height_px", 360)),
            max_marker_fill=float(p("max_marker_fill", 0.8)),
            max_instructions=int(p("max_instructions", 10000)))
        rate_hz = float(p("rate_hz", 30.0))
        mission_file = str(p("mission_file", ""))

        self.vm = MissionVM(self.vm_params)
        self.mission_file = ""
        self.cmd_publisher = self.create_publisher(NavCommand, "nav/command", 10)
        self.nav_control_publisher = self.create_publisher(String, "nav/control", 10)
        self.status_publisher = self.create_publisher(MissionStatus, "mission/status", 10)
        self.load_result_publisher = self.create_publisher(
            MissionLoadResult, "mission/load_result", LOAD_RESULT_QOS)
        self.create_subscription(MissionSource, "mission/source", self._on_source, SOURCE_QOS)
        self.create_subscription(String, "mission/control", self._on_control, 10)
        self.create_subscription(NavState, "nav/state", self._on_nav_state, 10)
        self.create_subscription(ArucoDetectionArray, "aruco/detections", self._on_detections,
                                 qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        if mission_file:
            self._load(mission_file)
        self.get_logger().info(
            f"{rate_hz} Hz; stop distances must be > "
            f"{self.compile_config.min_stop_for_ultrasonic():.2f} m (ultrasonic) and >= "
            f"{self.compile_config.min_visible_distance(marker_size):.2f} m (marker in view)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # --- callbacks ---------------------------------------------------------------------------

    def _on_control(self, msg: String) -> None:
        text = msg.data.strip()
        self.get_logger().info(f"control: {text}")
        if text.lower().startswith("load"):
            path = text[4:].strip()
            if not path:
                self.vm.load_failed(["load needs a path: 'load /path/mission.aru'"])
            else:
                self._load(path)
        else:
            self.vm.control(text, self._now())
        self._tick()

    def _on_source(self, msg: MissionSource) -> None:
        name = msg.name.strip() or "<mission/source>"
        self.get_logger().info(f"mission/source: '{name}' ({len(msg.source)} characters, "
                               f"request {msg.request_id})")
        self._load_source(msg.source, name, msg.request_id)
        self._tick()

    def _load(self, path: str) -> None:
        path = os.path.expanduser(path)
        try:
            with open(path, encoding="utf-8") as handle:
                source = handle.read()
        except OSError as error:
            self.vm.load_failed([f"{path}: {error.strerror}"])
            self.get_logger().error(f"cannot read {path}: {error.strerror}")
            self._publish_load_result(0, path, False, 0, self.vm.errors)
            return
        self._load_source(source, path, 0)

    def _load_source(self, source: str, name: str, request_id: int) -> bool:
        """Compile and load a program; answers on mission/load_result either way."""
        try:
            program = compile_source(source, self.compile_config)
        except MissionError as error:
            errors = [f"{name}:{d}" for d in error.diagnostics]
            self.vm.load_failed(errors)
            self.get_logger().error("mission rejected:\n  " + "\n  ".join(errors))
            self._publish_load_result(request_id, name, False, 0, errors)
            return False
        if not self.vm.load(program):
            # refused while a mission runs: the loaded one keeps running untouched
            self.get_logger().error("; ".join(self.vm.errors))
            self._publish_load_result(request_id, name, False, 0, self.vm.errors)
            return False
        self.mission_file = name
        self.get_logger().info(f"loaded {name}: {len(program)} instructions")
        self._publish_load_result(request_id, name, True, len(program), [])
        return True

    def _publish_load_result(self, request_id: int, name: str, ok: bool, count: int,
                             errors: list[str]) -> None:
        msg = MissionLoadResult()
        msg.request_id = int(request_id) & 0xFFFFFFFF
        msg.name = name
        msg.ok = ok
        msg.instruction_count = int(count)
        msg.errors = list(errors)
        self.load_result_publisher.publish(msg)

    def _on_nav_state(self, msg: NavState) -> None:
        self.vm.on_nav_state(NavFeedback(
            stamp=stamp_to_s(msg.header.stamp), running=msg.state == NavState.STATE_RUNNING,
            yaw=msg.yaw_rad, yaw_rate=msg.yaw_rate, turn_done=msg.turn_done,
            wait_reason=msg.wait_reason, obstacle_stop=msg.obstacle_stop,
            front_range=msg.front_range_m, ready=msg.ready), self._now())

    def _on_detections(self, msg: ArucoDetectionArray) -> None:
        detections = [Detection(d.id, d.distance_m, d.bearing_rad, d.in_plane_rot_deg)
                      for d in msg.detections]
        self.vm.on_detections(stamp_to_s(msg.header.stamp), detections, self._now())
        self._tick()   # the visual loop runs at the camera rate

    def _tick(self) -> None:
        previous = (self.vm.state, self.vm.sub, self.vm.pc)
        result = self.vm.tick(self._now())
        for control in result.nav_controls:
            self.nav_control_publisher.publish(String(data=control))
        cmd = NavCommand()
        cmd.mode = result.command.mode
        cmd.target_yaw_rad = float(result.command.target_yaw)
        cmd.forward_speed = float(result.command.forward_speed)
        self.cmd_publisher.publish(cmd)
        if (self.vm.state, self.vm.sub, self.vm.pc) != previous:
            status = self.vm.status()
            self.get_logger().info(
                f"{status.state} {status.substate} [{status.pc}/{status.count}] line "
                f"{status.line}: {status.instruction}"
                + (f" ({status.blocked_reason})" if status.blocked_reason else "")
                + (f" errors: {status.errors}" if status.errors else ""))
        self._publish_status()

    def _publish_status(self) -> None:
        s = self.vm.status()
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = s.state
        msg.substate = s.substate
        msg.blocked_reason = s.blocked_reason
        msg.instruction_index = s.pc
        msg.instruction_count = s.count
        msg.source_line = s.line
        msg.instruction = s.instruction
        msg.target_landmark = s.target_landmark
        msg.camera_distance_m = float(s.camera_distance)
        msg.ultrasonic_distance_m = float(s.ultrasonic_distance)
        msg.mission_file = self.mission_file
        msg.errors = s.errors
        self.status_publisher.publish(msg)


def _raise_keyboard_interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(args=None):
    # SIGINT/SIGTERM end spin() cleanly (rclpy's own handlers shut the context down under it)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
