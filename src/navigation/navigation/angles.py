"""Angle helpers. Every angular error is wrapped to (-pi, pi] before it reaches a controller."""

import math


def wrap(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    wrapped = math.remainder(angle, 2.0 * math.pi)  # [-pi, pi]
    return math.pi if wrapped == -math.pi else wrapped


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))
