"""Mission virtual machine (pure, no ROS): runs a compiled .aru program.

Inputs: navigation feedback (NavState), ArUco frames and control commands. Outputs: a NavCommand
every tick and control requests for navigation ("start_mission", "start", "pause", "halt",
"estop", "reset"). Times are seconds on one clock shared with the stamps (ROS time).

Mission states (not to be confused with navigation's WAIT/RUNNING):
  IDLE      no program               READY     program loaded, not started
  STARTING  waiting for navigation   RUNNING   executing instruction `pc`
  PAUSED    paused by the operator   BLOCKED   navigation stopped by itself (obstacle, watchdog)
  DONE      halt reached             FAULT     search/blocked timeout, refused start, ...
  ESTOP     emergency stop (needs `stop`, then `start`)
"""

import math
from collections import deque
from dataclasses import dataclass, field
from enum import StrEnum

from mission.dsl.compiler import (HaltInstr, Instr, JumpInstr, MoveInstr, TurnInstr, TurnSpec,
                                  WaitInstr)

MODE_STOP, MODE_HOLD_HEADING, MODE_TURN_IN_PLACE = 0, 1, 2


def wrap(angle: float) -> float:
    wrapped = math.remainder(angle, 2.0 * math.pi)
    return math.pi if wrapped == -math.pi else wrapped


class State(StrEnum):
    IDLE = "IDLE"
    READY = "READY"
    STARTING = "STARTING"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    BLOCKED = "BLOCKED"
    DONE = "DONE"
    FAULT = "FAULT"
    ESTOP = "ESTOP"


class Sub(StrEnum):
    NONE = ""
    SEARCH = "SEARCH"
    ALIGN = "ALIGN"
    APPROACH = "APPROACH"
    ARRIVED = "ARRIVED"
    TURN = "TURN"
    WAIT = "WAIT"


@dataclass(frozen=True)
class VmParams:
    v_min: float = 0.15                 # normalized forward speed limits while approaching
    v_max: float = 0.5
    approach_gain: float = 1.0          # speed per metre of (distance - stop)
    # arrived when the distance is within the move's stop +- tol (the robot never backs up, so
    # closer than stop - tol counts too) for arrived_detections consecutive detections. Once
    # one detection is inside, the band edge moves out by stop_hysteresis_m: noise around
    # stop + tol does not reset the count.
    stop_hysteresis_m: float = 0.02
    arrived_detections: int = 3
    arrive_settle_s: float = 0.3        # MODE_STOP after arriving, before the turn
    align_tol_rad: float = math.radians(5.0)
    lost_timeout_s: float = 1.0         # landmark unseen this long during APPROACH -> SEARCH
    lost_speed_factor: float = 0.5      # speed factor while the landmark is briefly lost
    visible_s: float = 0.3              # a detection younger than this = landmark visible
    search_timeout_s: float = 30.0
    search_sweep_rad: float = math.radians(45.0)
    search_look_s: float = 0.3          # look (stopped) before turning when a search starts
    blocked_timeout_s: float = 30.0
    start_timeout_s: float = 3.0        # navigation must reach RUNNING within this
    marker_size_m: float = 0.193        # what aruco_processing_node assumes
    turn_check_tol_rad: float = math.radians(5.0)
    turn_split_rad: float = math.radians(135.0)   # larger turns go through a midpoint
    waypoint_pass_rad: float = math.radians(30.0)
    yaw_history_s: float = 2.0


@dataclass(frozen=True)
class NavFeedback:
    stamp: float
    running: bool
    yaw: float
    yaw_rate: float
    turn_done: bool
    wait_reason: str
    obstacle_stop: bool
    front_range: float
    ready: bool


@dataclass(frozen=True)
class Detection:
    id: int
    distance_m: float
    bearing_rad: float
    in_plane_rot_deg: float


@dataclass(frozen=True)
class NavCmd:
    mode: int
    target_yaw: float
    forward_speed: float


@dataclass(frozen=True)
class TickResult:
    command: NavCmd
    nav_controls: list[str]


@dataclass
class Observation:
    """Last detection assigned to the target landmark."""
    target_yaw: float     # yaw (mission frame) pointing at the marker = yaw_at_image + bearing
    bearing: float
    distance: float       # rescaled to the landmark's real size
    received: float


class TurnPlan:
    """Turn to `target`; turns larger than split_rad go through the midpoint first, so that a
    180 deg turn keeps its direction (left for +180) instead of depending on the sign of noise."""

    def __init__(self, start_yaw: float, delta: float, params: VmParams, now: float):
        self.params = params
        self.target = wrap(start_yaw + delta)
        if abs(delta) > params.turn_split_rad:
            self.waypoints = [wrap(start_yaw + delta / 2.0), self.target]
        else:
            self.waypoints = [self.target]
        self.index = 0
        self.final_since = now if len(self.waypoints) == 1 else math.inf

    def current(self, yaw: float, now: float) -> float:
        if (self.index < len(self.waypoints) - 1
                and abs(wrap(self.waypoints[self.index] - yaw)) < self.params.waypoint_pass_rad):
            self.index += 1
            self.final_since = now
        return self.waypoints[self.index]

    def restart(self, now: float) -> None:
        if self.index == len(self.waypoints) - 1:
            self.final_since = now

    def done(self, fb: NavFeedback) -> bool:
        # turn_done must come from a NavState computed after the final target was sent
        return (self.index == len(self.waypoints) - 1 and fb.turn_done
                and fb.stamp > self.final_since + 0.05
                and abs(wrap(self.target - fb.yaw)) < self.params.turn_check_tol_rad)


@dataclass
class Status:
    state: str
    substate: str
    blocked_reason: str
    pc: int
    count: int
    line: int
    instruction: str
    target_landmark: str
    camera_distance: float
    ultrasonic_distance: float
    errors: list[str] = field(default_factory=list)


class MissionVM:
    def __init__(self, params: VmParams | None = None):
        self.p = params or VmParams()
        self.program: list[Instr] = []
        self.state = State.IDLE
        self.sub = Sub.NONE
        self.pc = -1
        self.errors: list[str] = []
        self.blocked_reason = ""
        self.fb: NavFeedback | None = None
        self.yaw_history: deque[tuple[float, float]] = deque()
        self.outbox: list[str] = []
        # STARTING bookkeeping
        self.starting_since = 0.0
        self.starting_fresh = True
        self.state_before_start = State.READY
        # instruction bookkeeping
        self.obs: Observation | None = None
        self.close_count = 0
        self.loops = 0                      # loop iterations completed since the last start
        self.sub_since = 0.0
        self.search_since = 0.0
        self.search_targets: list[float] = []
        self.plan: TurnPlan | None = None
        self.wait_left = 0.0
        self.blocked_since = 0.0
        self.last_tick: float | None = None

    # --- program and control -----------------------------------------------------------------

    def load(self, program: list[Instr]) -> bool:
        if self.state in (State.STARTING, State.RUNNING, State.PAUSED, State.BLOCKED,
                          State.ESTOP):
            self.errors = [f"cannot load while {self.state.value}: send 'stop' first"]
            return False
        self.program = list(program)
        self.state = State.READY
        self.sub = Sub.NONE
        self.pc = -1
        self.errors = []
        return True

    def load_failed(self, errors: list[str]) -> None:
        if self.state in (State.IDLE, State.READY, State.DONE, State.FAULT):
            self.program, self.state, self.pc = [], State.IDLE, -1
        self.errors = list(errors)

    def control(self, command: str, now: float) -> None:
        command = command.strip().lower()
        if command == "estop":
            self.outbox.append("estop")
            self.state, self.sub = State.ESTOP, Sub.NONE
        elif command == "stop":
            if self.state == State.ESTOP:
                self.outbox.append("reset")
            self.outbox.append("halt")
            self.state = State.READY if self.program else State.IDLE
            self.sub, self.pc, self.blocked_reason = Sub.NONE, -1, ""
        elif command == "start":
            if self.state in (State.PAUSED, State.BLOCKED):
                self._request_start(now, fresh=False)
            elif self.state in (State.READY, State.DONE, State.FAULT):
                self._request_start(now, fresh=True)
            elif self.state == State.IDLE:
                self.errors = ["no mission loaded"]
            elif self.state == State.ESTOP:
                self.errors = ["e-stop active: send 'stop' first, then 'start'"]
        elif command == "resume":
            if self.state in (State.PAUSED, State.BLOCKED):
                self._request_start(now, fresh=False)
        elif command == "pause":
            if self.state in (State.RUNNING, State.BLOCKED):
                self.outbox.append("pause")
                self.state = State.PAUSED
        else:
            self.errors = [f"unknown command '{command}'"]

    def _request_start(self, now: float, fresh: bool) -> None:
        if not self.program:
            self.errors = ["no mission loaded"]
            return
        self.errors = []
        self.state_before_start = self.state
        self.starting_fresh = fresh
        self.starting_since = now
        self.state = State.STARTING
        self.outbox.append("start_mission" if fresh else "start")

    # --- inputs ------------------------------------------------------------------------------

    def on_nav_state(self, fb: NavFeedback, now: float) -> None:
        self.fb = fb
        self.yaw_history.append((fb.stamp, fb.yaw))
        while self.yaw_history and fb.stamp - self.yaw_history[0][0] > self.p.yaw_history_s:
            self.yaw_history.popleft()

        if self.state == State.STARTING and fb.running and fb.stamp >= self.starting_since:
            if self.starting_fresh:
                self.yaw_history.clear()   # the mission frame was just reset
                self.yaw_history.append((fb.stamp, fb.yaw))
                self.state = State.RUNNING
                self.pc = 0
                self.loops = 0
                self._start_instruction(now)
            else:
                self._resume(now)
        elif self.state == State.RUNNING and not fb.running:
            if fb.wait_reason == "ESTOP":
                self.state, self.sub = State.ESTOP, Sub.NONE
            else:
                self.state = State.BLOCKED
                self.blocked_reason = fb.wait_reason
                self.blocked_since = now
        elif self.state == State.BLOCKED and fb.running:
            self._resume(now)       # navigation resumed on its own (obstacle_resume_mode auto)
        elif self.state in (State.BLOCKED, State.PAUSED) and fb.wait_reason == "ESTOP":
            self.state, self.sub = State.ESTOP, Sub.NONE

    def yaw_at(self, stamp: float) -> float | None:
        """Robot yaw when the image was taken (latest state not after it)."""
        if not self.yaw_history:
            return None
        best = self.yaw_history[0][1]
        for t, yaw in self.yaw_history:
            if t > stamp:
                break
            best = yaw
        return best

    def on_detections(self, stamp: float, detections: list[Detection], now: float) -> None:
        instr = self._instr()
        if not isinstance(instr, MoveInstr):
            return
        yaw = self.yaw_at(stamp)
        if yaw is None:
            return
        lm = instr.landmark
        best: tuple[float, Observation] | None = None
        for det in detections:
            if det.id != lm.id or not math.isfinite(det.distance_m):
                continue
            if lm.rot is not None and int(round(det.in_plane_rot_deg)) % 360 != lm.rot:
                continue
            target_yaw = wrap(yaw + det.bearing_rad)
            if abs(wrap(target_yaw - lm.heading_rad)) >= lm.tol_rad:
                continue   # same id, but another landmark (or a reflection) in another heading
            obs = Observation(target_yaw, det.bearing_rad,
                              det.distance_m * lm.scale(self.p.marker_size_m), now)
            if best is None or abs(det.bearing_rad) < best[0]:
                best = (abs(det.bearing_rad), obs)
        if best is None:
            return
        self.obs = best[1]
        if self.state == State.RUNNING and self.sub == Sub.APPROACH:
            if self._in_stop_band(instr):
                self.close_count += 1
            else:
                self.close_count = 0

    def _in_stop_band(self, instr: MoveInstr) -> bool:
        limit = instr.stop_m + instr.stop_tol_m
        if self.close_count > 0:
            limit += self.p.stop_hysteresis_m
        return self.obs is not None and self.obs.distance <= limit

    # --- execution ---------------------------------------------------------------------------

    def _instr(self) -> Instr | None:
        return self.program[self.pc] if 0 <= self.pc < len(self.program) else None

    def _set_sub(self, sub: Sub, now: float) -> None:
        self.sub = sub
        self.sub_since = now

    def _yaw(self) -> float:
        return self.fb.yaw if self.fb is not None else 0.0

    def _start_instruction(self, now: float) -> None:
        instr = self._instr()
        self.obs = None
        self.close_count = 0
        self.plan = None
        if instr is None:
            self._finish(now)
        elif isinstance(instr, MoveInstr):
            self._start_search(now)
        elif isinstance(instr, TurnInstr):
            self.plan = self._plan(instr.spec, self._yaw(), now)
            self._set_sub(Sub.TURN, now)
        elif isinstance(instr, WaitInstr):
            self.wait_left = instr.seconds
            self._set_sub(Sub.WAIT, now)
        elif isinstance(instr, HaltInstr):
            self._finish(now)
        elif isinstance(instr, JumpInstr):
            # end of a loop body: back to its first instruction (never a jump: the compiler
            # rejects empty and nested loops)
            if isinstance(self.program[instr.target], JumpInstr):
                self._fault(f"invalid loop at line {instr.line}")
                return
            self.pc = instr.target
            self.loops += 1
            self._start_instruction(now)

    def _plan(self, spec: TurnSpec, yaw: float, now: float) -> TurnPlan:
        delta = spec.angle_rad if not spec.absolute else wrap(spec.angle_rad - yaw)
        return TurnPlan(yaw, delta, self.p, now)

    def _next(self, now: float) -> None:
        self.pc += 1
        self._start_instruction(now)

    def _finish(self, now: float) -> None:
        self.outbox.append("halt")
        self.state, self.sub = State.DONE, Sub.NONE

    def _fault(self, reason: str) -> None:
        self.outbox.append("halt")
        self.errors = [reason]
        self.state, self.sub = State.FAULT, Sub.NONE

    def _visible(self, now: float) -> bool:
        return self.obs is not None and now - self.obs.received <= self.p.visible_s

    def _start_search(self, now: float) -> None:
        instr = self._instr()
        assert isinstance(instr, MoveInstr)
        heading, sweep = instr.landmark.heading_rad, self.p.search_sweep_rad
        self.search_targets = [heading, wrap(heading + sweep), wrap(heading - sweep)]
        self.search_since = now
        self.plan = None
        self._set_sub(Sub.SEARCH, now)

    def _resume(self, now: float) -> None:
        """Continue the current instruction; never skip it nor count it as done."""
        self.state = State.RUNNING
        self.blocked_reason = ""
        instr = self._instr()
        if isinstance(instr, MoveInstr):
            self.close_count = 0
            self.plan = None
            if self._visible(now):
                self._set_sub(Sub.ALIGN, now)
            else:
                self._start_search(now)
        elif isinstance(instr, TurnInstr) and self.plan is not None:
            self.plan.restart(now)
        elif instr is None:
            self.pc = 0
            self._start_instruction(now)

    def tick(self, now: float) -> TickResult:
        dt = 0.0 if self.last_tick is None else max(0.0, now - self.last_tick)
        self.last_tick = now
        command = self._stop_command()

        if self.state == State.STARTING and now - self.starting_since > self.p.start_timeout_s:
            reason = self.fb.wait_reason if self.fb else "no nav/state"
            ready = self.fb.ready if self.fb else False
            self.errors = [f"navigation did not start (wait_reason={reason}, ready={ready})"]
            self.state = self.state_before_start
            if self.state == State.BLOCKED:
                self.blocked_since = min(self.blocked_since, now)
        elif self.state == State.BLOCKED and now - self.blocked_since > self.p.blocked_timeout_s:
            self._fault(f"blocked for more than {self.p.blocked_timeout_s:.0f} s "
                        f"({self.blocked_reason})")
        elif self.state == State.RUNNING and self.fb is not None:
            command = self._run(now, dt)

        controls, self.outbox = self.outbox, []
        return TickResult(command, controls)

    def _stop_command(self) -> NavCmd:
        return NavCmd(MODE_STOP, self._yaw(), 0.0)

    def _run(self, now: float, dt: float) -> NavCmd:
        instr = self._instr()
        fb = self.fb
        assert fb is not None
        if isinstance(instr, WaitInstr):
            self.wait_left -= dt
            if self.wait_left <= 0.0:
                self._next(now)
            return self._stop_command()
        if isinstance(instr, TurnInstr):
            return self._turn_step(fb, now, self._next)
        if isinstance(instr, MoveInstr):
            return self._move_step(instr, fb, now)
        self._finish(now)
        return self._stop_command()

    def _turn_step(self, fb: NavFeedback, now: float, on_done) -> NavCmd:
        assert self.plan is not None
        target = self.plan.current(fb.yaw, now)
        if self.plan.done(fb):
            on_done(now)
            return self._stop_command()
        return NavCmd(MODE_TURN_IN_PLACE, target, 0.0)

    def _move_step(self, instr: MoveInstr, fb: NavFeedback, now: float) -> NavCmd:
        p = self.p
        if self.sub == Sub.SEARCH:
            if self._visible(now):
                self._set_sub(Sub.ALIGN, now)
            elif now - self.search_since > p.search_timeout_s:
                self._fault(f"landmark '{instr.landmark.name}' not found in "
                            f"{p.search_timeout_s:.0f} s")
                return self._stop_command()
            elif now - self.sub_since < p.search_look_s:
                return self._stop_command()
            else:
                if self.plan is None or self.plan.done(fb):
                    target = self.search_targets.pop(0)
                    self.search_targets.append(target)
                    self.plan = TurnPlan(fb.yaw, wrap(target - fb.yaw), p, now)
                return NavCmd(MODE_TURN_IN_PLACE, self.plan.current(fb.yaw, now), 0.0)

        if self.sub in (Sub.ALIGN, Sub.APPROACH):
            assert self.obs is not None
            age = now - self.obs.received
            if age > p.lost_timeout_s:
                self._start_search(now)
                return self._stop_command()
            if self.sub == Sub.ALIGN:
                if age <= p.visible_s and abs(self.obs.bearing) < p.align_tol_rad:
                    self._set_sub(Sub.APPROACH, now)
                    self.close_count = 0
                else:
                    return NavCmd(MODE_TURN_IN_PLACE, self.obs.target_yaw, 0.0)
            if self.close_count >= p.arrived_detections:
                self._set_sub(Sub.ARRIVED, now)
                return self._stop_command()
            if self._in_stop_band(instr):
                speed = 0.0   # inside the stop band: wait for the confirmations
            else:
                speed = min(p.v_max, max(p.v_min, p.approach_gain
                                         * (self.obs.distance - instr.stop_m)))
                if age > p.visible_s:
                    speed *= p.lost_speed_factor
            return NavCmd(MODE_HOLD_HEADING, self.obs.target_yaw, speed)

        if self.sub == Sub.ARRIVED:
            if now - self.sub_since < p.arrive_settle_s:
                return self._stop_command()
            if instr.then is None:
                self._next(now)
                return self._stop_command()
            self.plan = self._plan(instr.then, fb.yaw, now)   # from the yaw on arrival
            self._set_sub(Sub.TURN, now)

        if self.sub == Sub.TURN:
            return self._turn_step(fb, now, self._next)
        return self._stop_command()

    # --- status ------------------------------------------------------------------------------

    def status(self) -> Status:
        instr = self._instr()
        target = instr.landmark.name if isinstance(instr, MoveInstr) else ""
        return Status(
            state=self.state.value, substate=self.sub.value if self.state == State.RUNNING
            or self.state == State.BLOCKED else "",
            blocked_reason=self.blocked_reason if self.state == State.BLOCKED else "",
            pc=self.pc, count=len(self.program), line=instr.line if instr else 0,
            instruction=instr.text if instr else "", target_landmark=target,
            camera_distance=self.obs.distance if self.obs is not None else math.nan,
            ultrasonic_distance=self.fb.front_range if self.fb is not None else math.nan,
            errors=list(self.errors))
