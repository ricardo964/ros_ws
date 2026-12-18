"""ROS side of navigation_node: parameters -> NavParams, and the topic-based MotorDriver."""

import math

from rclpy.node import Node
from std_msgs.msg import Bool, Float64

from navigation.attitude import AttitudeParams
from navigation.core import NavParams
from navigation.fsm import ResumeMode
from navigation.heading_controller import TurnDoneParams
from navigation.motor_io import MotorFault
from navigation.pid import PidGains
from navigation.safety_gate import ConfigError, SafetyParams

PID_DEFAULTS = {
    "pid_heading": {"kp": 1.5, "ki": 0.1, "kd": 0.05, "i_max": 0.2, "out_max": 0.4},
    "pid_turn": {"kp": 1.0, "ki": 0.2, "kd": 0.05, "i_max": 0.3, "out_max": 0.6},
}


def declare_nav_params(node: Node) -> NavParams:
    """Declare every parameter (defaults documented in config/navigation.yaml) -> NavParams."""
    def p(name, default):
        return node.declare_parameter(name, default).value

    gains = {}
    for pid, defaults in PID_DEFAULTS.items():
        gains[pid] = PidGains(**{k: float(p(f"{pid}.{k}", v)) for k, v in defaults.items()})

    control_rate_hz = float(p("control_rate_hz", 100.0))
    resume = str(p("obstacle_resume_mode", "manual")).lower()
    try:
        resume_mode = ResumeMode(resume)
    except ValueError as error:
        raise ConfigError("obstacle_resume_mode must be 'manual' or 'auto'") from error

    safety = SafetyParams(
        obstacle_stop_distance_m=float(p("obstacle_stop_distance_m", 0.15)),
        obstacle_release_distance_m=float(p("obstacle_release_distance_m", 0.20)),
        obstacle_release_time_s=float(p("obstacle_release_time_s", 0.5)),
        us_timeout_s=float(p("us_timeout_ms", 200)) / 1000.0,
        us_max_invalid=int(p("us_max_invalid", 5)),
        slowdown_enabled=bool(p("slowdown_enabled", True)),
        slowdown_distance_m=float(p("slowdown_distance_m", 0.40)),
        v_min_safe=float(p("v_min_safe", 0.15)),
        v_max_real_mps=float(p("v_max_real_mps", 0.35)),
        braking_distance_m=float(p("braking_distance_m", 0.03)),
        us_rate_hz=float(p("us_rate_hz", 30.0)),
        control_rate_hz=control_rate_hz,
        us_min_range_m=float(p("us_min_range_m", 0.02)),
    )
    return NavParams(
        control_rate_hz=control_rate_hz,
        attitude=AttitudeParams(kp=float(p("mahony.kp", 2.0)), ki=float(p("mahony.ki", 0.005)),
                                gyro_calib_s=float(p("gyro_calib_s", 2.0))),
        pid_heading=gains["pid_heading"],
        pid_turn=gains["pid_turn"],
        turn_done=TurnDoneParams(
            turn_tolerance_rad=math.radians(float(p("turn_tolerance_deg", 2.0))),
            rate_tolerance=float(p("rate_tolerance", 0.05)),
            settle_time_s=float(p("settle_time_s", 0.2))),
        min_duty=float(p("min_duty", 0.25)),
        max_accel=float(p("max_accel", 2.0)),
        imu_timeout_s=float(p("imu_timeout_ms", 100)) / 1000.0,
        cmd_timeout_s=float(p("cmd_timeout_ms", 500)) / 1000.0,
        obstacle_resume_mode=resume_mode,
        safety=safety,
    )


class TopicMotorDriver:
    """MotorDriver for the existing `motor` package (motor_driver node, SBC MotorShield).

    Publishes motor/pwm_left and motor/pwm_right in % (-100..100) and enables both motors.
    motor_driver applies a 0 command at once in its callback, and stops on its own if these
    messages stop arriving for its command_timeout (0.5 s): a second safety layer if this node
    dies. Repeated stop commands are sent at most every `repeat_stop_s` (the first one always
    goes out immediately).
    """

    def __init__(self, node: Node, repeat_stop_s: float = 0.05):
        self.node = node
        self.repeat_stop_s = repeat_stop_s
        self.pwm = {side: node.create_publisher(Float64, f"motor/pwm_{side}", 10)
                    for side in ("left", "right")}
        self.enable_pub = {side: node.create_publisher(Bool, f"motor/en_{side}", 10)
                           for side in ("left", "right")}
        self.stopped_at: float | None = None
        self.enable(True)

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def enable(self, enabled: bool) -> None:
        for publisher in self.enable_pub.values():
            publisher.publish(Bool(data=enabled))

    def _publish(self, left: float, right: float) -> None:
        try:
            self.pwm["left"].publish(Float64(data=100.0 * left))
            self.pwm["right"].publish(Float64(data=100.0 * right))
        except Exception as error:  # noqa: BLE001 - any rclpy publish failure is a motor fault
            raise MotorFault(str(error)) from error

    def set(self, left: float, right: float) -> None:
        self.stopped_at = None
        self._publish(left, right)

    def stop(self) -> None:
        now = self._now()
        if self.stopped_at is not None and now - self.stopped_at < self.repeat_stop_s:
            return
        self.stopped_at = now
        self._publish(0.0, 0.0)
