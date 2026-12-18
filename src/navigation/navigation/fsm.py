"""WAIT / RUNNING state machine of navigation_node (pure function, no ROS).

step(state, events, readiness, resume_mode) -> (new_state, actions)

Several events can arrive in the same cycle; the one with the highest priority wins (lower
Event value = higher priority). Priority order for RUNNING -> WAIT:
estop > obstacle > IMU watchdog > ultrasonic watchdog > command watchdog > driver error > stop.
"""

from dataclasses import dataclass, replace
from enum import Enum, IntEnum


class NavMode(IntEnum):
    """Same values as robot_interfaces/NavState."""
    WAIT = 0
    RUNNING = 1


class Event(IntEnum):
    ESTOP = 0
    OBSTACLE = 1
    IMU_TIMEOUT = 2
    US_TIMEOUT = 3
    CMD_TIMEOUT = 4
    MOTOR_FAULT = 5
    HALT = 6              # stop / pause / halt from the mission (or the operator)
    ESTOP_RESET = 7
    START = 8
    OBSTACLE_CLEARED = 9  # the gate released the obstacle stop (auto resume)


# Event -> wait_reason published in NavState
REASONS = {
    Event.ESTOP: "ESTOP",
    Event.OBSTACLE: "OBSTACLE",
    Event.IMU_TIMEOUT: "IMU_TIMEOUT",
    Event.US_TIMEOUT: "US_TIMEOUT",
    Event.CMD_TIMEOUT: "CMD_TIMEOUT",
    Event.MOTOR_FAULT: "MOTOR_FAULT",
    Event.HALT: "MISSION_HALT",
}
STOP_EVENTS = tuple(REASONS)  # every event that forces RUNNING -> WAIT
# faults after which the operator must restart by hand (they cancel an automatic resume)
MANUAL_RESUME_EVENTS = (Event.IMU_TIMEOUT, Event.US_TIMEOUT, Event.CMD_TIMEOUT,
                        Event.MOTOR_FAULT, Event.HALT)


class ResumeMode(Enum):
    MANUAL = "manual"   # after an obstacle stop, stay in WAIT until a new start
    AUTO = "auto"       # go back to RUNNING when the gate releases the stop


class Action(Enum):
    STOP_MOTORS = "STOP_MOTORS"   # PWM to 0 now, without the ramp
    RESET_PID = "RESET_PID"       # also drops the active command (back to MODE_STOP)
    LOG = "LOG"


@dataclass(frozen=True)
class Readiness:
    """Preconditions for WAIT -> RUNNING."""
    calibrated: bool
    imu_ok: bool
    us_ok: bool
    obstacle_stop: bool

    def ok(self) -> bool:
        return self.calibrated and self.imu_ok and self.us_ok and not self.obstacle_stop

    def why_not(self) -> str:
        missing = [name for name, bad in (
            ("gyro not calibrated", not self.calibrated),
            ("IMU not healthy", not self.imu_ok),
            ("ultrasonic not healthy", not self.us_ok),
            ("obstacle stop active", self.obstacle_stop)) if bad]
        return ", ".join(missing) or "ready"


@dataclass(frozen=True)
class FsmState:
    mode: NavMode = NavMode.WAIT
    wait_reason: str = "IDLE"
    estop_latched: bool = False
    auto_resume_pending: bool = False


@dataclass(frozen=True)
class StepResult:
    state: FsmState
    actions: tuple[Action, ...]
    message: str = ""   # log text when Action.LOG is present

    @property
    def transitioned(self) -> bool:
        return Action.RESET_PID in self.actions


def _to_wait(state: FsmState, event: Event, resume_mode: ResumeMode) -> StepResult:
    reason = REASONS[event]
    new = replace(state, mode=NavMode.WAIT, wait_reason=reason,
                  estop_latched=state.estop_latched or event == Event.ESTOP,
                  auto_resume_pending=event == Event.OBSTACLE and resume_mode == ResumeMode.AUTO)
    return StepResult(new, (Action.STOP_MOTORS, Action.RESET_PID, Action.LOG),
                      f"RUNNING -> WAIT ({reason})")


def _to_running(state: FsmState, why: str) -> StepResult:
    new = replace(state, mode=NavMode.RUNNING, wait_reason="", auto_resume_pending=False)
    return StepResult(new, (Action.RESET_PID, Action.LOG), f"WAIT -> RUNNING ({why})")


def step(state: FsmState, events, readiness: Readiness,
         resume_mode: ResumeMode = ResumeMode.MANUAL) -> StepResult:
    events = sorted(set(events))

    if Event.ESTOP in events:
        if state.mode == NavMode.RUNNING:
            return _to_wait(state, Event.ESTOP, resume_mode)
        new = replace(state, wait_reason="ESTOP", estop_latched=True, auto_resume_pending=False)
        log = () if state.estop_latched else (Action.LOG,)
        return StepResult(new, (Action.STOP_MOTORS, *log), "e-stop latched in WAIT")

    if state.mode == NavMode.RUNNING:
        stops = [e for e in events if e in STOP_EVENTS]
        if stops:
            return _to_wait(state, stops[0], resume_mode)  # sorted: highest priority first
        return StepResult(state, ())

    # --- WAIT ----------------------------------------------------------------------------
    if Event.ESTOP_RESET in events and state.estop_latched:
        state = replace(state, estop_latched=False, wait_reason="IDLE")
        return StepResult(state, (Action.STOP_MOTORS, Action.LOG), "e-stop reset")

    # faults that need a manual restart cancel a pending automatic resume
    manual = [e for e in events if e in MANUAL_RESUME_EVENTS]
    if manual and state.auto_resume_pending:
        state = replace(state, auto_resume_pending=False, wait_reason=REASONS[manual[0]])
        return StepResult(state, (Action.STOP_MOTORS, Action.LOG),
                          f"automatic resume cancelled ({state.wait_reason})")
    if Event.HALT in events and state.wait_reason != "MISSION_HALT" and not state.estop_latched:
        return StepResult(replace(state, wait_reason="MISSION_HALT"), (Action.STOP_MOTORS,))

    if Event.START in events:
        if state.estop_latched:
            return StepResult(state, (Action.STOP_MOTORS, Action.LOG),
                              "start refused: e-stop latched (send reset first)")
        if not readiness.ok():
            return StepResult(state, (Action.STOP_MOTORS, Action.LOG),
                              f"start refused: {readiness.why_not()}")
        return _to_running(state, "start")

    if (Event.OBSTACLE_CLEARED in events and state.auto_resume_pending
            and not state.estop_latched and readiness.ok()):
        return _to_running(state, "obstacle cleared, automatic resume")

    return StepResult(state, (Action.STOP_MOTORS,))
