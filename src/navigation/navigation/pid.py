"""Heading PID with derivative on the measurement and conditional-integration anti-windup."""

from dataclasses import dataclass

from navigation.angles import clamp


@dataclass(frozen=True)
class PidGains:
    kp: float
    ki: float
    kd: float
    i_max: float    # |integral term| limit (output units)
    out_max: float  # |output| limit

    def __post_init__(self) -> None:
        if min(self.kp, self.ki, self.kd) < 0.0:
            raise ValueError("PID gains must be >= 0")
        if self.i_max < 0.0 or self.out_max <= 0.0:
            raise ValueError("i_max must be >= 0 and out_max > 0")


class Pid:
    """u = kp*e + I - kd*rate.

    The derivative acts on the measured yaw rate (gyro z, bias removed) instead of on the error,
    so a set-point step does not produce a derivative kick: with a constant target,
    d(error)/dt = -d(yaw)/dt = -rate.
    Anti-windup: the integral only grows while the output is not saturated, or when the error
    pulls the output back out of saturation; it is also clamped to +-i_max.
    """

    def __init__(self, gains: PidGains):
        self.gains = gains
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, rate: float, dt: float) -> float:
        g = self.gains
        proportional = g.kp * error
        derivative = -g.kd * rate
        unsaturated = proportional + self.integral + derivative
        saturated = abs(unsaturated) >= g.out_max
        if dt > 0.0 and (not saturated or error * unsaturated < 0.0):
            self.integral = clamp(self.integral + g.ki * error * dt, -g.i_max, g.i_max)
        return clamp(proportional + self.integral + derivative, -g.out_max, g.out_max)
