"""PID: feed-forward, integral action, anti-windup and derivative on the measurement."""

import pytest

from control.pid import PID


def test_feed_forward_only():
    pid = PID(kf=5.0, offset=10.0, output_min=-100, output_max=100)
    assert pid.update(4.0, 4.0, 0.02) == pytest.approx(30.0)    # 5 * 4 + 10
    assert pid.update(-4.0, -4.0, 0.02) == pytest.approx(-30.0)  # offset follows the sign
    assert pid.update(0.0, 0.0, 0.02) == 0.0                     # no offset at rest


def test_proportional_and_clamp():
    pid = PID(kp=10.0, output_min=-100, output_max=100)
    assert pid.update(5.0, 2.0, 0.02) == pytest.approx(30.0)
    assert pid.update(50.0, 0.0, 0.02) == 100.0


def test_integral_removes_steady_state_error():
    """First-order plant y' = (gain * u - y) / tau with a wrong feed-forward: PI converges."""
    pid = PID(kp=1.0, ki=5.0, kf=2.0, output_min=-100, output_max=100)
    gain, tau, dt, y = 0.2, 0.1, 0.02, 0.0   # true plant: 0.2 rad/s per % (kf should be 5)
    for _ in range(500):
        u = pid.update(10.0, y, dt)
        y += (gain * u - y) / tau * dt
    assert y == pytest.approx(10.0, abs=0.05)


def test_anti_windup():
    """Saturated for a long time (wheel blocked): the integral must not keep growing."""
    pid = PID(kp=1.0, ki=10.0, output_min=-100, output_max=100)
    for _ in range(1000):
        assert pid.update(200.0, 0.0, 0.02) == 100.0
    assert pid.integral <= 100.0
    # as soon as the error reverses, the output leaves the saturation quickly
    assert pid.update(0.0, 5.0, 0.02) < 100.0


def test_no_derivative_kick_on_setpoint_step():
    pid = PID(kd=1.0)
    pid.update(0.0, 0.0, 0.02)
    assert pid.update(100.0, 0.0, 0.02) == 0.0     # setpoint step: no kick
    assert pid.update(100.0, 1.0, 0.02) == pytest.approx(-50.0)  # -kd * dy/dt


def test_reset_and_bad_dt():
    pid = PID(ki=1.0)
    pid.update(1.0, 0.0, 1.0)
    assert pid.update(1.0, 0.0, 0.0) == pytest.approx(1.0)  # dt = 0 keeps the last output
    pid.reset()
    assert pid.integral == 0.0 and pid.output == 0.0
    with pytest.raises(ValueError):
        PID(output_min=1.0, output_max=-1.0)


def test_open_loop_feed_forward():
    from control.pid import feed_forward
    assert feed_forward(10.0, 5.0) == 50.0
    assert feed_forward(-10.0, 5.0, offset=8.0) == -58.0    # offset follows the sign
    assert feed_forward(0.0, 5.0, offset=8.0) == 0.0        # stopped: no PWM at all
    assert feed_forward(30.0, 5.0, limit=100.0) == 100.0
