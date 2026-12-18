"""Front ultrasonic safety stop (pure logic, no ROS).

SafetyGate is the last step before the motors: GatedMotor (motor_io.py) is the only object that
holds the MotorDriver, and its only way to move the wheels is through SafetyGate.filter().
See docs/SAFETY.md for the behaviour, its limits and the bench test procedure.
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from statistics import median


class ConfigError(ValueError):
    """Invalid or unsafe parameters: the node must not start with them."""


class GateStatus(Enum):
    OK = "OK"
    OBSTACLE = "OBSTACLE"        # obstacle stop latched (median <= stop distance, not released yet)
    US_TIMEOUT = "US_TIMEOUT"    # no messages, too many invalid readings, or no valid reading yet


@dataclass(frozen=True)
class SafetyParams:
    obstacle_stop_distance_m: float = 0.15
    obstacle_release_distance_m: float = 0.20
    obstacle_release_time_s: float = 0.5
    us_timeout_s: float = 0.2
    us_max_invalid: int = 5
    median_window: int = 3
    slowdown_enabled: bool = True
    slowdown_distance_m: float = 0.40
    v_min_safe: float = 0.15          # normalized forward speed at the stop distance
    # stopping-distance budget (see check_stopping_budget)
    v_max_real_mps: float = 0.35      # measured robot speed at forward_speed = 1
    braking_distance_m: float = 0.03  # measured coasting distance from v_max_real to standstill
    us_rate_hz: float = 30.0          # ultrasonic publishing rate
    control_rate_hz: float = 100.0
    us_min_range_m: float = 0.02

    def validate(self) -> None:
        if not 0.0 < self.obstacle_stop_distance_m < self.obstacle_release_distance_m:
            raise ConfigError("need 0 < obstacle_stop_distance_m < obstacle_release_distance_m "
                              "(hysteresis)")
        if self.obstacle_release_time_s < 0.0 or self.us_timeout_s <= 0.0:
            raise ConfigError("obstacle_release_time_s must be >= 0 and us_timeout_ms > 0")
        if self.us_max_invalid < 0 or self.median_window < 1:
            raise ConfigError("us_max_invalid must be >= 0 and the median window >= 1")
        if self.slowdown_enabled:
            if self.slowdown_distance_m <= self.obstacle_stop_distance_m:
                raise ConfigError("slowdown_distance_m must be > obstacle_stop_distance_m")
            if not 0.0 <= self.v_min_safe <= 1.0:
                raise ConfigError("v_min_safe must be in [0, 1]")
        check_stopping_budget(self)


def stopping_distance_m(p: SafetyParams) -> float:
    """Distance travelled at full speed from the moment the obstacle crosses the stop distance
    until the robot is still: one ultrasonic period (the reading that sees it may come up to one
    period late), the extra period of delay of the median of 3 (it needs two low readings), one
    control period (the loop also checks the gate), and the measured braking distance."""
    us_period = 1.0 / p.us_rate_hz
    median_delay = (p.median_window // 2) * us_period
    reaction_s = us_period + median_delay + 1.0 / p.control_rate_hz
    return p.v_max_real_mps * reaction_s + p.braking_distance_m


def check_stopping_budget(p: SafetyParams) -> None:
    """v_max_real * (us_period + loop latency) + braking < stop_distance - min_range,
    so the robot stops before the obstacle enters the sensor's blind zone."""
    needed = stopping_distance_m(p)
    available = p.obstacle_stop_distance_m - p.us_min_range_m
    if needed >= available:
        raise ConfigError(
            f"unsafe speed: the robot needs {needed:.3f} m to stop from {p.v_max_real_mps} m/s "
            f"but only {available:.3f} m (obstacle_stop_distance_m - min_range) are available; "
            "lower the speed (max forward_speed / v_max_real_mps), raise the ultrasonic rate or "
            "the stop distance")


class SafetyGate:
    def __init__(self, params: SafetyParams):
        params.validate()
        self.p = params
        self.valid: deque[float] = deque(maxlen=params.median_window)
        self.invalid_streak = 0
        self.last_message_time: float | None = None
        self.obstacle_stop = False
        self.clear_since: float | None = None
        self.last_range = math.nan  # last raw reading (diagnostics)

    # --- inputs ------------------------------------------------------------------------------

    def on_range(self, range_m: float, min_range: float, max_range: float, now: float) -> bool:
        """One ultrasonic reading. Returns True if this reading triggered the obstacle stop
        (the caller must stop the motors right away, in the same callback)."""
        self.last_message_time = now
        self.last_range = range_m
        if math.isfinite(range_m) and min_range <= range_m <= max_range:
            self.invalid_streak = 0
            self.valid.append(range_m)
        else:
            # no echo, NaN, inf or out of range: it is NOT a clear path
            self.invalid_streak += 1
            self.clear_since = None
            return False

        distance = self.median_range()
        if not self.obstacle_stop:
            if distance <= self.p.obstacle_stop_distance_m:
                self.obstacle_stop = True
                self.clear_since = None
                return True
            return False

        if distance >= self.p.obstacle_release_distance_m:
            if self.clear_since is None:
                self.clear_since = now
        else:
            self.clear_since = None
        self._try_release(now)
        return False

    def _try_release(self, now: float) -> None:
        if (self.obstacle_stop and self.clear_since is not None
                and now - self.clear_since >= self.p.obstacle_release_time_s):
            self.obstacle_stop = False
            self.clear_since = None

    # --- state -------------------------------------------------------------------------------

    def median_range(self) -> float:
        return median(self.valid) if self.valid else math.nan

    def healthy(self, now: float) -> bool:
        return (self.last_message_time is not None
                and now - self.last_message_time <= self.p.us_timeout_s
                and self.invalid_streak <= self.p.us_max_invalid
                and len(self.valid) > 0)

    def status(self, now: float) -> GateStatus:
        self._try_release(now)
        if self.obstacle_stop:
            return GateStatus.OBSTACLE
        if not self.healthy(now):
            return GateStatus.US_TIMEOUT
        return GateStatus.OK

    # --- outputs -----------------------------------------------------------------------------

    def limit_forward(self, forward: float) -> float:
        """Slow-down zone: between slowdown_distance_m and obstacle_stop_distance_m the forward
        speed is limited linearly down to v_min_safe. Only forward motion is limited (the
        sensor looks forward); the steering correction is not touched."""
        if forward <= 0.0 or not self.p.slowdown_enabled:
            return forward
        distance = self.median_range()
        if math.isnan(distance):
            return min(forward, self.p.v_min_safe)
        if distance >= self.p.slowdown_distance_m:
            return forward
        span = self.p.slowdown_distance_m - self.p.obstacle_stop_distance_m
        fraction = max(0.0, (distance - self.p.obstacle_stop_distance_m) / span)
        limit = self.p.v_min_safe + (1.0 - self.p.v_min_safe) * fraction
        return min(forward, limit)

    def filter(self, command: tuple[float, float], now: float) -> tuple[float, float]:
        """Last step before the motors: (0, 0) unless the gate is OK."""
        if self.status(now) is not GateStatus.OK:
            return 0.0, 0.0
        return command
