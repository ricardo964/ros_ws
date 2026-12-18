import math

import pytest

from navigation.angles import wrap
from navigation.heading_controller import HeadingController, Mode, TurnDoneParams
from navigation.mixer import Ramp, compensate_dead_zone, mix
from navigation.pid import Pid, PidGains

GAINS = PidGains(kp=1.0, ki=0.5, kd=0.2, i_max=0.3, out_max=0.6)


def test_wrap_range():
    assert wrap(math.pi) == math.pi
    assert wrap(-math.pi) == math.pi          # (-pi, pi]
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap(-7.0) == pytest.approx(-7.0 + 2 * math.pi)
    assert wrap(0.1) == pytest.approx(0.1)


def test_pid_proportional_and_saturation():
    pid = Pid(PidGains(kp=2.0, ki=0.0, kd=0.0, i_max=0.0, out_max=0.6))
    assert pid.update(0.1, 0.0, 0.01) == pytest.approx(0.2)
    assert pid.update(1.0, 0.0, 0.01) == pytest.approx(0.6)
    assert pid.update(-1.0, 0.0, 0.01) == pytest.approx(-0.6)


def test_pid_derivative_on_measurement_has_no_kick():
    pid = Pid(PidGains(kp=0.0, ki=0.0, kd=1.0, i_max=0.0, out_max=10.0))
    assert pid.update(0.0, 0.0, 0.01) == 0.0
    assert pid.update(1.0, 0.0, 0.01) == 0.0    # set-point step: no derivative kick
    assert pid.update(1.0, 0.5, 0.01) == pytest.approx(-0.5)  # opposes the measured rate


def test_pid_integral_clamped():
    pid = Pid(PidGains(kp=0.0, ki=10.0, kd=0.0, i_max=0.3, out_max=10.0))
    for _ in range(1000):
        pid.update(1.0, 0.0, 0.01)
    assert pid.integral == pytest.approx(0.3)


def test_pid_conditional_integration_while_saturated():
    pid = Pid(PidGains(kp=1.0, ki=1.0, kd=0.0, i_max=5.0, out_max=0.5))
    for _ in range(100):
        pid.update(2.0, 0.0, 0.01)   # saturated: the integral must not grow
    assert pid.integral == 0.0
    pid.update(0.1, 0.0, 0.01)       # back in the linear range: integrates
    assert pid.integral > 0.0


def test_pid_reset():
    pid = Pid(GAINS)
    pid.update(0.2, 0.0, 0.1)
    pid.reset()
    assert pid.integral == 0.0


def test_pid_rejects_bad_gains():
    with pytest.raises(ValueError):
        PidGains(kp=-1.0, ki=0.0, kd=0.0, i_max=0.0, out_max=1.0)


def test_mix_signs_and_rescale():
    assert mix(0.5, 0.0) == (0.5, 0.5)
    left, right = mix(0.0, 0.3)               # u > 0: right faster = turn left
    assert (left, right) == (-0.3, 0.3)
    left, right = mix(0.9, 0.3)
    assert right == pytest.approx(1.0)
    assert left / right == pytest.approx(0.6 / 1.2)  # ratio kept


def test_dead_zone():
    assert compensate_dead_zone(0.0, 0.25) == 0.0
    assert compensate_dead_zone(0.005, 0.25) == 0.0
    assert compensate_dead_zone(1.0, 0.25) == pytest.approx(1.0)
    assert compensate_dead_zone(0.1, 0.25) == pytest.approx(0.325)
    assert compensate_dead_zone(-0.1, 0.25) == pytest.approx(-0.325)


def test_ramp():
    ramp = Ramp(2.0)
    assert ramp.step(1.0, 0.1) == pytest.approx(0.2)
    assert ramp.step(1.0, 0.1) == pytest.approx(0.4)
    assert ramp.step(0.0, 0.1) == pytest.approx(0.2)
    ramp.reset()
    assert ramp.value == 0.0


def controller():
    return HeadingController(GAINS, GAINS, TurnDoneParams(math.radians(2.0), 0.05, 0.2))


def test_turn_done_needs_settle_time():
    c = controller()
    out = c.update(Mode.TURN_IN_PLACE, 0.0, 0.01, 0.0, 0.01, now=0.0)
    assert not out.turn_done
    out = c.update(Mode.TURN_IN_PLACE, 0.0, 0.01, 0.0, 0.01, now=0.1)
    assert not out.turn_done
    out = c.update(Mode.TURN_IN_PLACE, 0.0, 0.01, 0.0, 0.01, now=0.21)
    assert out.turn_done


def test_turn_done_requires_low_rate_and_resets_on_new_target():
    c = controller()
    for t in (0.0, 0.3):
        out = c.update(Mode.TURN_IN_PLACE, 0.0, 0.0, 0.2, 0.01, now=t)  # spinning through
    assert not out.turn_done
    c.update(Mode.TURN_IN_PLACE, 0.0, 0.0, 0.0, 0.01, now=1.0)
    assert c.update(Mode.TURN_IN_PLACE, 0.0, 0.0, 0.0, 0.01, now=1.3).turn_done
    # new target close to the current yaw: the settle time starts again
    assert not c.update(Mode.TURN_IN_PLACE, 0.01, 0.0, 0.0, 0.01, now=1.31).turn_done


def test_mode_change_resets_pid():
    c = controller()
    c.update(Mode.HOLD_HEADING, 0.5, 0.0, 0.0, 0.1, now=0.0)
    assert c.pids[Mode.HOLD_HEADING].integral != 0.0
    c.update(Mode.TURN_IN_PLACE, 0.5, 0.0, 0.0, 0.1, now=0.1)
    assert c.pids[Mode.HOLD_HEADING].integral == 0.0


def test_error_is_wrapped():
    c = controller()
    out = c.update(Mode.TURN_IN_PLACE, math.radians(170), math.radians(-170), 0.0, 0.01, 0.0)
    assert out.error == pytest.approx(math.radians(-20))  # the short way, to the right
