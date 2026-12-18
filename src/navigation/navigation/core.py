"""NavigationCore: everything navigation_node does, without ROS.

The node only converts messages and calls these methods; the integration tests drive the same
object with simulated sensors and a FakeMotorDriver. Times:
  - `now`: monotonic seconds of the caller (watchdogs, control loop).
  - IMU `stamp`: the sample's own timestamp (Mahony dt).
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, field

from navigation.angles import clamp, wrap
from navigation.attitude import AttitudeEstimator, AttitudeParams
from navigation.fsm import Action, Event, FsmState, NavMode, Readiness, ResumeMode, step
from navigation.heading_controller import HeadingController, Mode, TurnDoneParams
from navigation.mixer import Ramp, compensate_dead_zone, mix
from navigation.motor_io import GatedMotor, MotorDriver, MotorFault
from navigation.pid import PidGains
from navigation.safety_gate import GateStatus, SafetyGate, SafetyParams

Logger = Callable[[str, str], None]  # (level: "info" | "warn" | "error", message)


def _no_log(_level: str, _message: str) -> None:
    pass


@dataclass(frozen=True)
class NavParams:
    control_rate_hz: float = 100.0
    attitude: AttitudeParams = field(default_factory=AttitudeParams)
    pid_heading: PidGains = PidGains(kp=1.5, ki=0.1, kd=0.05, i_max=0.2, out_max=0.4)
    pid_turn: PidGains = PidGains(kp=1.0, ki=0.2, kd=0.05, i_max=0.3, out_max=0.6)
    turn_done: TurnDoneParams = field(default_factory=TurnDoneParams)
    min_duty: float = 0.25
    max_accel: float = 2.0            # normalized command per second
    imu_timeout_s: float = 0.1
    cmd_timeout_s: float = 0.5
    obstacle_resume_mode: ResumeMode = ResumeMode.MANUAL
    safety: SafetyParams = field(default_factory=SafetyParams)


@dataclass
class ActiveCommand:
    mode: Mode = Mode.STOP
    target_yaw: float = 0.0       # mission frame
    forward_speed: float = 0.0


@dataclass(frozen=True)
class NavStatus:
    mode: NavMode
    wait_reason: str
    yaw: float                  # mission frame
    yaw_rate: float
    heading_error: float
    turn_done: bool
    front_range: float          # NaN if no valid reading
    obstacle_stop: bool
    ready: bool
    output: tuple[float, float]  # last wheel commands actually sent


class Throttle:
    """At most one message per key every `period` seconds."""

    def __init__(self, period: float):
        self.period = period
        self.last: dict[str, float] = {}

    def ok(self, key: str, now: float) -> bool:
        last = self.last.get(key)
        if last is None or now - last >= self.period:
            self.last[key] = now
            return True
        return False


class NavigationCore:
    def __init__(self, params: NavParams, driver: MotorDriver, log: Logger = _no_log):
        if params.control_rate_hz <= 0.0:
            raise ValueError("control_rate_hz must be > 0")
        if not 0.0 <= params.min_duty < 1.0:
            raise ValueError("min_duty must be in [0, 1)")
        self.p = params
        self._log_sink = log
        self.throttle = Throttle(1.0)
        self.gate = SafetyGate(params.safety)          # validates the safety parameters
        self.motor = GatedMotor(self.gate, driver)     # the driver is only reachable from here
        self.attitude = AttitudeEstimator(params.attitude)
        self.controller = HeadingController(params.pid_heading, params.pid_turn, params.turn_done)
        self.ramps = (Ramp(params.max_accel), Ramp(params.max_accel))
        self.fsm = FsmState()
        self.command = ActiveCommand()
        self.yaw_reference = 0.0          # absolute filter yaw that is 0 in the mission frame
        self.last_imu_time: float | None = None
        self.last_cmd_time: float | None = None
        self.running_since = 0.0
        self.last_step_time: float | None = None
        self.pending: set[Event] = set()
        self.last_control = (0.0, 0.0, False)  # (heading error, turn, turn_done)
        self.motor.stop()

    def log(self, level: str, message: str) -> None:
        """Logging must never break the safety path: a failing logger is ignored."""
        try:
            self._log_sink(level, message)
        except Exception:  # noqa: BLE001
            pass

    # --- inputs ------------------------------------------------------------------------------

    def on_imu(self, stamp: float, gyro: tuple[float, float, float],
               acc: tuple[float, float, float], now: float) -> None:
        self.last_imu_time = now
        if not all(math.isfinite(v) for v in (*gyro, *acc)):
            if self.throttle.ok("imu_nan", now):
                self.log("warn", "non-finite IMU sample discarded")
            return
        self.attitude.update(stamp, gyro, acc, calibration_allowed=self.fsm.mode == NavMode.WAIT)

    def on_range(self, range_m: float, min_range: float, max_range: float, now: float) -> None:
        if self.gate.on_range(range_m, min_range, max_range, now):
            # immediate reaction, in this same callback: PWM to 0 without the ramp
            self._stop_motors()
            self.log("warn", f"OBSTACLE at {self.gate.median_range():.3f} m "
                             f"(<= {self.p.safety.obstacle_stop_distance_m} m): stop")
            self._apply_events({Event.OBSTACLE}, now)

    def on_command(self, mode: int, target_yaw: float, forward_speed: float, now: float) -> None:
        try:
            parsed = Mode(mode)
        except ValueError:
            if self.throttle.ok("bad_mode", now):
                self.log("warn", f"NavCommand with unknown mode {mode} ignored")
            return
        if not (math.isfinite(target_yaw) and math.isfinite(forward_speed)):
            if self.throttle.ok("bad_cmd", now):
                self.log("warn", "NavCommand with non-finite values ignored")
            return
        self.last_cmd_time = now
        if self.fsm.mode != NavMode.RUNNING:
            return  # commands are not stored in WAIT: RUNNING starts from MODE_STOP
        if parsed != self.command.mode:
            self.controller.reset()
        self.command = ActiveCommand(parsed, wrap(target_yaw), clamp(forward_speed, -1.0, 1.0))

    def on_control(self, command: str, now: float) -> None:
        """start | start_mission | stop | pause | halt | estop | reset"""
        command = command.strip().lower()
        if command == "estop":
            self._apply_events({Event.ESTOP}, now)
        elif command == "reset":
            self._apply_events({Event.ESTOP_RESET}, now)
        elif command in ("stop", "pause", "halt"):
            self._apply_events({Event.HALT}, now)
        elif command in ("start", "start_mission"):
            was_running = self.fsm.mode == NavMode.RUNNING
            self._apply_events({Event.START}, now)
            if command == "start_mission" and (self.fsm.mode == NavMode.RUNNING
                                               and not was_running):
                # yaw 0 of the mission frame = the robot's yaw now; kept until the next mission
                self.yaw_reference = self.attitude.yaw
                self.log("info", "new mission: yaw reference set")
        else:
            self.log("warn", f"unknown control command '{command}'")

    # --- control loop ------------------------------------------------------------------------

    def control_step(self, now: float) -> NavStatus:
        dt = 0.0 if self.last_step_time is None else now - self.last_step_time
        self.last_step_time = now
        self._apply_events(self._watchdog_events(now), now)

        if self.fsm.mode == NavMode.RUNNING:
            try:
                self._run(dt, now)
            except MotorFault as error:
                self.log("error", f"motor driver error: {error}")
                self._apply_events({Event.MOTOR_FAULT}, now)
        else:
            self.last_control = (0.0, 0.0, False)
            self._stop_motors()
        return self.status(now)

    def _run(self, dt: float, now: float) -> None:
        cmd = self.command
        yaw = self.yaw
        rate = self.attitude.yaw_rate
        out = self.controller.update(cmd.mode, cmd.target_yaw, yaw, rate, dt, now)
        self.last_control = (out.error, out.turn, out.turn_done)
        if cmd.mode == Mode.HOLD_HEADING:
            forward = self.gate.limit_forward(cmd.forward_speed)
        else:
            forward = 0.0
        left, right = mix(forward, out.turn) if cmd.mode != Mode.STOP else (0.0, 0.0)
        left = compensate_dead_zone(self.ramps[0].step(left, dt), self.p.min_duty)
        right = compensate_dead_zone(self.ramps[1].step(right, dt), self.p.min_duty)
        self.motor.write(left, right, now)   # SafetyGate.filter() inside
        if self.motor.last_output == (0.0, 0.0):
            for ramp in self.ramps:
                ramp.reset()   # a gated stop must not leave the ramp "at speed"

    def _watchdog_events(self, now: float) -> set[Event]:
        events: set[Event] = set()
        status = self.gate.status(now)
        if status is GateStatus.OBSTACLE:
            events.add(Event.OBSTACLE)
        elif status is GateStatus.US_TIMEOUT:
            events.add(Event.US_TIMEOUT)
        else:
            events.add(Event.OBSTACLE_CLEARED)
        if not self.imu_ok(now):
            events.add(Event.IMU_TIMEOUT)
        if self.fsm.mode == NavMode.RUNNING:
            last = max(self.last_cmd_time or 0.0, self.running_since)
            if now - last > self.p.cmd_timeout_s:
                events.add(Event.CMD_TIMEOUT)
        return events

    def _apply_events(self, events: set[Event], now: float) -> None:
        result = step(self.fsm, events, self.readiness(now), self.p.obstacle_resume_mode)
        previous = self.fsm
        self.fsm = result.state
        for action in result.actions:
            if action == Action.STOP_MOTORS:
                self._stop_motors()
            elif action == Action.RESET_PID:
                self.controller.reset()
                self.command = ActiveCommand()
            elif action == Action.LOG:
                level = "warn" if result.state.mode == NavMode.WAIT else "info"
                self.log(level, result.message)
        if previous.mode != NavMode.RUNNING and self.fsm.mode == NavMode.RUNNING:
            self.running_since = now

    def _stop_motors(self) -> None:
        for ramp in self.ramps:
            ramp.reset()
        try:
            self.motor.stop()
        except MotorFault as error:
            if self.throttle.ok("stop_fault", self.last_step_time or 0.0):
                self.log("error", f"motor driver error while stopping: {error}")

    def shutdown(self) -> None:
        """Always leave the motors stopped (node exit, SIGINT, SIGTERM)."""
        self._stop_motors()

    # --- state -------------------------------------------------------------------------------

    @property
    def yaw(self) -> float:
        return wrap(self.attitude.yaw - self.yaw_reference)

    def imu_ok(self, now: float) -> bool:
        return self.last_imu_time is not None and now - self.last_imu_time <= self.p.imu_timeout_s

    def readiness(self, now: float) -> Readiness:
        return Readiness(calibrated=self.attitude.calibrated, imu_ok=self.imu_ok(now),
                         us_ok=self.gate.healthy(now), obstacle_stop=self.gate.obstacle_stop)

    def status(self, now: float) -> NavStatus:
        error, _turn, turn_done = self.last_control
        ready = self.readiness(now).ok() and not self.fsm.estop_latched
        return NavStatus(self.fsm.mode, self.fsm.wait_reason, self.yaw, self.attitude.yaw_rate,
                         error, turn_done, self.gate.median_range(), self.gate.obstacle_stop,
                         ready, self.motor.last_output)
