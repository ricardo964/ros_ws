"""Attitude (yaw) estimation: gyro bias calibration + Mahony filter (sensores.filters).

Without a magnetometer the Mahony filter can only correct roll and pitch (the accelerometer
does not see rotations about gravity), so yaw is the integrated, bias-corrected gyro and it
DRIFTS slowly (typically a few degrees per minute with an MPU-6050 after calibration). In
practice the ArUco landmarks correct the heading: every `move` steers on the measured bearing
to the marker, not on the absolute yaw.
"""

import math
from dataclasses import dataclass

from sensores.filters import MahonyFilter

GRAVITY = 9.80665  # m/s^2
MAX_DT_S = 0.1     # larger gaps between IMU samples are discarded (and restart dt)


@dataclass(frozen=True)
class AttitudeParams:
    kp: float = 2.0
    ki: float = 0.005
    acc_norm_min_g: float = 0.8
    acc_norm_max_g: float = 1.2
    gyro_calib_s: float = 2.0
    # calibration restarts if a gyro sample moves farther than this from the running mean,
    # i.e. if the robot is not still
    calib_still_rad_s: float = 0.05


def yaw_from_quaternion(q: tuple[float, float, float, float]) -> float:
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class GyroCalibrator:
    """Mean gyro over `duration_s` of sample time with the robot still."""

    def __init__(self, duration_s: float, still_threshold: float):
        if duration_s <= 0.0:
            raise ValueError("gyro_calib_s must be > 0")
        self.duration_s = duration_s
        self.still_threshold = still_threshold
        self.restarts = 0
        self._reset()

    def _reset(self) -> None:
        self.total = [0.0, 0.0, 0.0]
        self.count = 0
        self.start_stamp: float | None = None

    def add(self, stamp: float, gyro: tuple[float, float, float],
            acc_norm_ok: bool) -> tuple[float, float, float] | None:
        """Feed one sample; returns the bias once enough still time has been accumulated."""
        if self.count > 0:
            mean = [t / self.count for t in self.total]
            moving = any(abs(g - m) > self.still_threshold for g, m in zip(gyro, mean, strict=True))
            if moving or not acc_norm_ok:
                self.restarts += 1
                self._reset()
        if self.start_stamp is None:
            self.start_stamp = stamp
        for i in range(3):
            self.total[i] += gyro[i]
        self.count += 1
        if stamp - self.start_stamp >= self.duration_s and self.count >= 10:
            return (self.total[0] / self.count, self.total[1] / self.count,
                    self.total[2] / self.count)
        return None


class AttitudeEstimator:
    """Feeds IMU samples (base_link axes) to the Mahony filter with dt from the sample stamps.

    calibrated becomes True once the gyro bias has been measured; until then the yaw is not
    trustworthy and navigation refuses to start. The bias and the filter state are kept for the
    life of the node (a WAIT in the middle of a mission does not recalibrate).
    """

    def __init__(self, params: AttitudeParams):
        self.params = params
        acc_range = (params.acc_norm_min_g * GRAVITY, params.acc_norm_max_g * GRAVITY)
        self.mahony = MahonyFilter(params.kp, params.ki, acc_norm_range=acc_range)
        self.calibrator = GyroCalibrator(params.gyro_calib_s, params.calib_still_rad_s)
        self.bias: tuple[float, float, float] | None = None
        self.last_stamp: float | None = None
        self.yaw_rate = 0.0
        self.discarded = 0

    @property
    def calibrated(self) -> bool:
        return self.bias is not None

    @property
    def yaw(self) -> float:
        """Absolute filter yaw in (-pi, pi] (0 if the filter has not started)."""
        return yaw_from_quaternion(self.mahony.q) if self.mahony.q is not None else 0.0

    def update(self, stamp: float, gyro: tuple[float, float, float],
               acc: tuple[float, float, float], calibration_allowed: bool) -> bool:
        """One sample (stamp in s, gyro rad/s, acc m/s^2). Returns False if it was discarded."""
        acc_norm = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        acc_ok = (self.params.acc_norm_min_g * GRAVITY <= acc_norm
                  <= self.params.acc_norm_max_g * GRAVITY)

        if self.bias is None and calibration_allowed:
            bias = self.calibrator.add(stamp, gyro, acc_ok)
            if bias is not None:
                self.bias = bias
                self.mahony.q = None  # restart from the accelerometer with the new bias

        if self.last_stamp is None:
            self.last_stamp = stamp
            return False
        dt = stamp - self.last_stamp
        if dt <= 0.0:
            self.discarded += 1  # duplicated or out-of-order sample: keep the last stamp
            return False
        self.last_stamp = stamp
        if dt > MAX_DT_S:
            self.discarded += 1  # gap: do not integrate a huge step
            return False

        bias = self.bias or (0.0, 0.0, 0.0)
        unbiased = (gyro[0] - bias[0], gyro[1] - bias[1], gyro[2] - bias[2])
        self.yaw_rate = unbiased[2]
        self.mahony.update(unbiased, acc, dt)
        return True
