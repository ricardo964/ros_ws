"""PID controller with feed-forward and anti-windup, and an open-loop feed-forward helper
(no ROS dependencies, so they are unit-tested)."""

import math


def feed_forward(setpoint: float, gain: float, offset: float = 0.0,
                 limit: float = math.inf) -> float:
    """Open-loop output for a setpoint: gain * setpoint + offset * sign(setpoint), clamped.

    For a motor without encoder: setpoint = wheel speed (rad/s), output = PWM %. `gain` is the
    PWM per rad/s (~ 100 / no-load speed) and `offset` the PWM needed to start moving (deadband).
    A zero setpoint gives exactly 0 (no offset), so a stopped wheel gets no PWM.
    """
    if setpoint == 0.0:
        return 0.0
    output = gain * setpoint + math.copysign(offset, setpoint)
    return max(-limit, min(limit, output))


class PID:
    """Discrete PID with output limits, anti-windup and derivative on the measurement.

        u = kf * setpoint + offset + kp * e + ki * integral(e dt) - kd * d(measurement)/dt
        e = setpoint - measurement

    - Feed-forward (kf, offset): kf maps the setpoint straight to an output (for a motor:
      PWM % per rad/s), so the PID only corrects the error. `offset` is added with the
      setpoint's sign to overcome static friction (the motor deadband); 0 when setpoint = 0.
    - Derivative on the measurement (not on the error): a step in the setpoint does not
      produce a derivative kick.
    - Anti-windup (conditional integration): while the output is saturated, the integral
      only accumulates if the error pushes the output back inside the limits. The integral
      term is also clamped to the output range.
    """

    def __init__(self, kp: float = 0.0, ki: float = 0.0, kd: float = 0.0,
                 kf: float = 0.0, offset: float = 0.0,
                 output_min: float = -math.inf, output_max: float = math.inf):
        if output_min > output_max:
            raise ValueError("output_min must be <= output_max")
        self.kp, self.ki, self.kd = kp, ki, kd
        self.kf, self.offset = kf, offset
        self.output_min, self.output_max = output_min, output_max
        self.reset()

    def reset(self):
        """Clear the integral and the derivative memory (e.g. when the robot stops)."""
        self.integral = 0.0
        self.last_measurement = None
        self.output = 0.0

    def _clamp(self, value: float) -> float:
        return max(self.output_min, min(self.output_max, value))

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """One control step: returns the output for this setpoint and measurement."""
        if dt <= 0.0:
            return self.output
        error = setpoint - measurement

        feed_forward = self.kf * setpoint
        if setpoint != 0.0:
            feed_forward += math.copysign(self.offset, setpoint)

        derivative = 0.0
        if self.last_measurement is not None:
            derivative = -self.kd * (measurement - self.last_measurement) / dt
        self.last_measurement = measurement

        # tentative integral; kept only if it does not deepen a saturation
        integral = self._clamp(self.integral + self.ki * error * dt)
        unclamped = feed_forward + self.kp * error + integral + derivative
        saturated_high = unclamped > self.output_max and error > 0.0
        saturated_low = unclamped < self.output_min and error < 0.0
        if not (saturated_high or saturated_low):
            self.integral = integral

        self.output = self._clamp(feed_forward + self.kp * error + self.integral + derivative)
        return self.output
