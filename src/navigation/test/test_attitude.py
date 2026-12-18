import math

import pytest

from navigation.attitude import GRAVITY, AttitudeEstimator, AttitudeParams

STILL_ACC = (0.0, 0.0, GRAVITY)
BIAS = (0.01, -0.02, 0.015)


def feed(est, t0, seconds, rate_z=0.0, dt=0.01, calibration_allowed=True, acc=STILL_ACC):
    t = t0
    for _ in range(round(seconds / dt)):
        gyro = (BIAS[0], BIAS[1], BIAS[2] + rate_z)
        est.update(t, gyro, acc, calibration_allowed)
        t += dt
    return t


def calibrated_estimator():
    est = AttitudeEstimator(AttitudeParams(gyro_calib_s=2.0))
    t = feed(est, 0.0, 2.2)
    assert est.calibrated
    return est, t


def test_calibration_measures_bias():
    est, _ = calibrated_estimator()
    assert est.bias == pytest.approx(BIAS, abs=1e-9)


def test_no_calibration_while_running():
    est = AttitudeEstimator(AttitudeParams(gyro_calib_s=0.5))
    feed(est, 0.0, 1.0, calibration_allowed=False)
    assert not est.calibrated


def test_calibration_restarts_when_moving():
    est = AttitudeEstimator(AttitudeParams(gyro_calib_s=1.0))
    t = feed(est, 0.0, 0.5)
    t = feed(est, t, 0.1, rate_z=0.5)     # robot bumped
    assert not est.calibrated
    assert est.calibrator.restarts > 0
    feed(est, t, 1.2)
    assert est.calibrated
    assert est.bias[2] == pytest.approx(BIAS[2], abs=1e-6)


def test_yaw_stable_when_still():
    est, t = calibrated_estimator()
    yaw0 = est.yaw
    feed(est, t, 60.0)
    assert abs(est.yaw - yaw0) < math.radians(0.5)


def test_known_rate_integrates_to_expected_yaw():
    est, t = calibrated_estimator()
    yaw0 = est.yaw
    feed(est, t, 2.0, rate_z=math.radians(45.0))   # 45 deg/s for 2 s = +90 deg (left)
    assert est.yaw - yaw0 == pytest.approx(math.radians(90.0), abs=math.radians(1.0))


def test_bad_dt_discarded():
    est, t = calibrated_estimator()
    yaw0 = est.yaw
    assert not est.update(t - 1.0, (0.0, 0.0, 5.0), STILL_ACC, False)   # dt <= 0
    assert not est.update(t + 0.5, (0.0, 0.0, 5.0), STILL_ACC, False)   # dt > 0.1 s
    assert est.yaw == pytest.approx(yaw0)


def test_accelerometer_correction_skipped_out_of_range():
    est, t = calibrated_estimator()
    est.update(t, BIAS, (0.0, 0.0, 1.5 * GRAVITY), False)   # 1.5 g: bump
    assert not est.mahony.last_correction_applied
    est.update(t + 0.01, BIAS, STILL_ACC, False)
    assert est.mahony.last_correction_applied
