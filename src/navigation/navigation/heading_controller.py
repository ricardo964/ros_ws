"""Heading control for MODE_HOLD_HEADING and MODE_TURN_IN_PLACE (separate gains per mode)."""

import math
from dataclasses import dataclass
from enum import IntEnum

from navigation.angles import wrap
from navigation.pid import Pid, PidGains


class Mode(IntEnum):
    """Same values as robot_interfaces/NavCommand."""
    STOP = 0
    HOLD_HEADING = 1
    TURN_IN_PLACE = 2


@dataclass(frozen=True)
class TurnDoneParams:
    turn_tolerance_rad: float = math.radians(2.0)
    rate_tolerance: float = 0.05   # rad/s
    settle_time_s: float = 0.2


@dataclass(frozen=True)
class ControlOutput:
    turn: float            # u, positive = turn left
    error: float           # wrap(target - yaw)
    turn_done: bool


class HeadingController:
    def __init__(self, heading_gains: PidGains, turn_gains: PidGains, done: TurnDoneParams):
        self.pids = {Mode.HOLD_HEADING: Pid(heading_gains), Mode.TURN_IN_PLACE: Pid(turn_gains)}
        self.done = done
        self.mode = Mode.STOP
        self.target: float | None = None
        self.settled_since: float | None = None

    def reset(self) -> None:
        """Called on every navigation state transition and every mode change."""
        for pid in self.pids.values():
            pid.reset()
        self.settled_since = None
        self.target = None

    def update(self, mode: Mode, target: float, yaw: float, yaw_rate: float, dt: float,
               now: float) -> ControlOutput:
        if mode != self.mode:
            self.reset()
            self.mode = mode
        if mode == Mode.STOP:
            return ControlOutput(0.0, 0.0, False)
        if self.target is None or wrap(target - self.target) != 0.0:
            self.settled_since = None  # new target: turn_done must be earned again
        self.target = target

        error = wrap(target - yaw)
        turn = self.pids[mode].update(error, yaw_rate, dt)

        turn_done = False
        if mode == Mode.TURN_IN_PLACE:
            within = (abs(error) < self.done.turn_tolerance_rad
                      and abs(yaw_rate) < self.done.rate_tolerance)
            if within:
                if self.settled_since is None:
                    self.settled_since = now
                turn_done = now - self.settled_since >= self.done.settle_time_s
            else:
                self.settled_since = None
        return ControlOutput(turn, error, turn_done)
