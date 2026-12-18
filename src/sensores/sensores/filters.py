"""Filters used by the sensor nodes (no ROS or GPIO dependencies, so they can be unit-tested)."""

import math
from collections import deque
from statistics import median

from sensores.rotations import quaternion_from_rpy


class ExponentialLowPass:
    """Exponential low-pass filter: y[k] = alpha * x[k] + (1 - alpha) * y[k-1].

    alpha in (0, 1]: 1 = no filtering, closer to 0 = smoother but slower.
    Time constant: tau ~= dt * (1 - alpha) / alpha. The first sample initializes the output.
    """

    def __init__(self, alpha: float):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        self.alpha = alpha
        self.output = None

    def update(self, sample: float) -> float:
        if self.output is None:
            self.output = sample
        else:
            self.output = self.alpha * sample + (1.0 - self.alpha) * self.output
        return self.output


class MedianFilter:
    """Moving median over the last `window` samples (rejects isolated spikes)."""

    def __init__(self, window: int):
        if window < 1:
            raise ValueError("window must be >= 1")
        self.samples = deque(maxlen=window)

    def update(self, sample: float) -> float:
        self.samples.append(sample)
        return median(self.samples)


class MahonyFilter:
    """Mahony complementary filter (IMU only: gyroscope + accelerometer, no magnetometer).

    The quaternion q = (w, x, y, z) rotates vectors from the body frame to the world frame
    (z up). The accelerometer corrects roll and pitch; yaw is the integrated gyro (it drifts).
    kp: proportional gain of the accelerometer correction. ki: integral gain (gyro bias).
    acc_norm_range: optional (low, high) accelerometer norm, in the units of `acc`. Outside it
    the robot is accelerating (or bumping) and the accelerometer no longer points along gravity,
    so that step skips the correction and only integrates the gyro.
    """

    def __init__(self, kp: float = 1.0, ki: float = 0.0, acc_norm_range=None):
        self.kp = kp
        self.ki = ki
        self.acc_norm_range = acc_norm_range
        self.q = None
        self.integral_error = [0.0, 0.0, 0.0]
        self.last_correction_applied = False

    def initialize(self, acc):
        """Start with roll and pitch from the gravity direction (yaw = 0)."""
        ax, ay, az = acc
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.hypot(ay, az))
        self.q = quaternion_from_rpy(roll, pitch, 0.0)
        self.integral_error = [0.0, 0.0, 0.0]

    def update(self, gyro, acc, dt: float):
        """gyro in rad/s, acc in any unit (it is normalized), both in the body frame."""
        if self.q is None:
            self.initialize(acc)
        w, x, y, z = self.q
        gx, gy, gz = gyro

        norm = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        in_range = (self.acc_norm_range is None
                    or self.acc_norm_range[0] <= norm <= self.acc_norm_range[1])
        self.last_correction_applied = norm > 0.0 and in_range
        if self.last_correction_applied:
            ax, ay, az = acc[0] / norm, acc[1] / norm, acc[2] / norm
            # world z axis (gravity reaction, what the accelerometer reads at rest) in the body frame
            vx = 2.0 * (x * z - w * y)
            vy = 2.0 * (w * x + y * z)
            vz = w * w - x * x - y * y + z * z
            # error = measured x estimated
            error = (ay * vz - az * vy, az * vx - ax * vz, ax * vy - ay * vx)
            if self.ki > 0.0:
                for i in range(3):
                    self.integral_error[i] += self.ki * error[i] * dt
            gx += self.kp * error[0] + self.integral_error[0]
            gy += self.kp * error[1] + self.integral_error[1]
            gz += self.kp * error[2] + self.integral_error[2]

        # q_dot = 0.5 * q (x) (0, gyro)
        half_dt = 0.5 * dt
        w, x, y, z = (w + (-x * gx - y * gy - z * gz) * half_dt,
                      x + (w * gx + y * gz - z * gy) * half_dt,
                      y + (w * gy - x * gz + z * gx) * half_dt,
                      z + (w * gz + x * gy - y * gx) * half_dt)
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        self.q = (w / norm, x / norm, y / norm, z / norm)
        return self.q
