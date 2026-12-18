"""Differential-drive mixing, dead-zone compensation and acceleration ramp.

All values are normalized wheel commands in [-1, 1] (1 = 100 % PWM).
"""

from navigation.angles import clamp


def mix(forward: float, turn: float) -> tuple[float, float]:
    """left = v - u, right = v + u (u > 0 turns left, REP-103). If a wheel exceeds 1, both are
    scaled by the same factor so the ratio, and therefore the curvature, is kept."""
    left, right = forward - turn, forward + turn
    largest = max(abs(left), abs(right))
    if largest > 1.0:
        left, right = left / largest, right / largest
    return left, right


def compensate_dead_zone(command: float, min_duty: float, epsilon: float = 0.01) -> float:
    """Map (0, 1] to [min_duty, 1] so a small command still overcomes the motor's static friction.
    |command| < epsilon is 0: it avoids buzzing the motors around zero."""
    if abs(command) < epsilon:
        return 0.0
    magnitude = min_duty + (1.0 - min_duty) * min(abs(command), 1.0)
    return magnitude if command > 0.0 else -magnitude


class Ramp:
    """Limits how fast a command changes (max_accel in command units per second).
    Safety stops bypass it: they call reset() and write 0 directly."""

    def __init__(self, max_accel: float):
        if max_accel <= 0.0:
            raise ValueError("max_accel must be > 0")
        self.max_accel = max_accel
        self.value = 0.0

    def reset(self) -> None:
        self.value = 0.0

    def step(self, target: float, dt: float) -> float:
        max_step = self.max_accel * max(dt, 0.0)
        self.value += clamp(target - self.value, -max_step, max_step)
        return self.value
