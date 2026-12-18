import math

import pytest

from navigation.motor_io import FakeMotorDriver, GatedMotor
from navigation.safety_gate import (ConfigError, GateStatus, SafetyGate, SafetyParams,
                                    stopping_distance_m)

MIN, MAX = 0.02, 4.0


def gate_with(readings, t0=0.0, period=1 / 30, **params):
    gate = SafetyGate(SafetyParams(**params))
    t = t0
    for r in readings:
        gate.on_range(r, MIN, MAX, t)
        t += period
    return gate, t


def test_clear_path_is_ok_and_passes_commands():
    gate, t = gate_with([1.0, 1.0, 1.0])
    assert gate.status(t) is GateStatus.OK
    assert gate.filter((0.5, 0.4), t) == (0.5, 0.4)


def test_median_triggers_at_stop_distance():
    gate, t = gate_with([1.0, 1.0, 1.0])
    assert not gate.on_range(0.14, MIN, MAX, t)          # one low reading: median 1.0
    assert gate.on_range(0.13, MIN, MAX, t + 0.03)       # two low: median 0.14 <= 0.15
    assert gate.status(t + 0.03) is GateStatus.OBSTACLE


def test_exactly_at_stop_distance_triggers():
    gate, t = gate_with([0.15, 0.15])
    assert gate.obstacle_stop


def test_single_spike_rejected():
    gate, t = gate_with([1.0, 1.0, 0.05, 1.0, 1.0])
    assert not gate.obstacle_stop


def test_gate_overrides_any_command():
    gate, t = gate_with([0.1, 0.1, 0.1])
    driver = FakeMotorDriver()
    motor = GatedMotor(gate, driver)
    for cmd in ((1.0, 1.0), (-1.0, 1.0), (0.3, -0.3), (-0.5, -0.5)):  # incl. in-place turns
        assert motor.write(*cmd, t) == (0.0, 0.0)
        assert (driver.left, driver.right) == (0.0, 0.0)


def test_hysteresis_and_release_time():
    gate, t = gate_with([0.10, 0.10, 0.10])
    assert gate.obstacle_stop
    gate, t = gate_with([0.10, 0.10, 0.10, 0.18, 0.18, 0.18, 0.18])   # between 0.15 and 0.20
    assert gate.obstacle_stop
    # >= 0.20 m continuously for 0.5 s releases
    for _ in range(10):
        gate.on_range(0.25, MIN, MAX, t)
        t += 1 / 30
    assert gate.obstacle_stop                 # ~0.27 s with median >= 0.2: not yet
    for _ in range(10):
        gate.on_range(0.25, MIN, MAX, t)
        t += 1 / 30
    assert not gate.obstacle_stop
    assert gate.status(t) is GateStatus.OK


def test_release_timer_restarts_if_distance_drops():
    gate, t = gate_with([0.1, 0.1, 0.1, 0.3, 0.3, 0.3, 0.3, 0.17, 0.17, 0.3, 0.3, 0.3])
    assert gate.obstacle_stop


def test_invalid_readings_are_not_clear():
    gate, t = gate_with([0.1, 0.1, 0.1] + [math.inf] * 30)
    assert gate.obstacle_stop                  # inf never releases the stop


def test_too_many_invalid_readings_is_timeout():
    gate, t = gate_with([1.0, 1.0] + [math.inf] * 5)
    assert gate.status(t) is GateStatus.OK     # 5 invalid: still tolerated
    gate.on_range(math.nan, MIN, MAX, t)
    assert gate.status(t) is GateStatus.US_TIMEOUT
    assert gate.filter((0.5, 0.5), t) == (0.0, 0.0)
    gate.on_range(1.0, MIN, MAX, t + 0.03)     # a valid reading recovers
    assert gate.status(t + 0.03) is GateStatus.OK


def test_out_of_range_and_no_message_timeout():
    gate, t = gate_with([1.0, 0.01, 9.0])     # below min / above max are invalid
    assert gate.invalid_streak == 2
    assert gate.status(t + 0.25) is GateStatus.US_TIMEOUT   # no message for > 200 ms


def test_no_reading_yet_is_unhealthy():
    gate = SafetyGate(SafetyParams())
    assert gate.status(0.0) is GateStatus.US_TIMEOUT


def test_slowdown_zone():
    gate, _ = gate_with([1.0])
    assert gate.limit_forward(0.8) == 0.8
    gate, _ = gate_with([0.40])
    assert gate.limit_forward(0.8) == pytest.approx(0.8)
    gate, _ = gate_with([0.275])               # halfway between 0.40 and 0.15
    assert gate.limit_forward(0.8) == pytest.approx(0.15 + 0.85 * 0.5)
    gate, _ = gate_with([0.16])
    assert gate.limit_forward(0.8) == pytest.approx(0.15 + 0.85 * 0.04, abs=1e-6)
    assert gate.limit_forward(-0.5) == -0.5    # backwards is not limited by a front sensor
    gate, _ = gate_with([0.2], slowdown_enabled=False)
    assert gate.limit_forward(0.8) == 0.8


def test_stopping_budget_default_is_safe():
    assert stopping_distance_m(SafetyParams()) < 0.15 - 0.02


def test_stopping_budget_rejects_fast_robot():
    with pytest.raises(ConfigError, match="unsafe speed"):
        SafetyGate(SafetyParams(v_max_real_mps=1.5))


def test_hysteresis_must_be_ordered():
    with pytest.raises(ConfigError):
        SafetyGate(SafetyParams(obstacle_release_distance_m=0.10))
