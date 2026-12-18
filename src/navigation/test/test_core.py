import math

import pytest

from navigation.attitude import GRAVITY
from navigation.core import NavigationCore, NavParams
from navigation.fsm import NavMode, ResumeMode
from navigation.heading_controller import Mode
from navigation.motor_io import FakeMotorDriver
from navigation.safety_gate import ConfigError, SafetyParams

DT = 0.01


class Rig:
    """NavigationCore with a fake driver and hand-fed sensors at 100 Hz."""

    def __init__(self, **params):
        self.driver = FakeMotorDriver()
        self.logs: list[tuple[str, str]] = []
        self.core = NavigationCore(NavParams(**params), self.driver,
                                   lambda lvl, msg: self.logs.append((lvl, msg)))
        self.t = 0.0
        self.range_m = 1.0
        self.rate_z = 0.0
        self.imu = True
        self.us = True

    def tick(self, seconds=DT):
        for _ in range(max(1, round(seconds / DT))):
            self.t += DT
            if self.imu:
                self.core.on_imu(self.t, (0.0, 0.0, self.rate_z), (0.0, 0.0, GRAVITY), self.t)
            if self.us and round(self.t / DT) % 3 == 0:
                self.core.on_range(self.range_m, 0.02, 4.0, self.t)
            self.status = self.core.control_step(self.t)
        return self.status

    def command(self, mode=Mode.HOLD_HEADING, target=0.0, speed=0.5):
        self.core.on_command(int(mode), target, speed, self.t)

    def start(self, which="start_mission"):
        self.tick(2.5)   # gyro calibration
        self.core.on_control(which, self.t)
        assert self.core.fsm.mode == NavMode.RUNNING, self.logs

    def drive(self, seconds, **cmd):
        for _ in range(round(seconds / DT)):
            self.command(**cmd)
            self.tick()


def test_waits_for_calibration_before_start():
    rig = Rig()
    rig.tick(0.5)
    rig.core.on_control("start", rig.t)
    assert rig.core.fsm.mode == NavMode.WAIT
    assert any("not calibrated" in m for _, m in rig.logs)
    rig.start()


def test_runs_and_drives_forward():
    rig = Rig()
    rig.start()
    rig.drive(1.0, speed=0.5)
    left, right = rig.driver.left, rig.driver.right
    assert left > 0.3 and right > 0.3
    assert rig.status.mode == NavMode.RUNNING


def test_wait_keeps_motors_at_zero_and_ignores_commands():
    rig = Rig()
    rig.tick(2.5)
    for _ in range(50):
        rig.command(speed=1.0)
        rig.tick()
        assert (rig.driver.left, rig.driver.right) == (0.0, 0.0)


def test_obstacle_stops_in_the_range_callback_itself():
    rig = Rig()
    rig.start()
    rig.drive(1.0, speed=0.6)
    assert rig.driver.left > 0.0
    rig.core.on_range(0.12, 0.02, 4.0, rig.t)
    assert rig.driver.left > 0.0            # one low reading: median still clear
    rig.core.on_range(0.12, 0.02, 4.0, rig.t + 0.001)
    # same call: PWM already 0, without waiting for the control loop or the ramp
    assert (rig.driver.left, rig.driver.right) == (0.0, 0.0)
    assert rig.core.fsm.mode == NavMode.WAIT
    assert rig.core.fsm.wait_reason == "OBSTACLE"
    assert any(level == "warn" and "OBSTACLE at 0.120" in m for level, m in rig.logs)


def test_obstacle_blocks_turns_in_place_too():
    rig = Rig(obstacle_resume_mode=ResumeMode.AUTO)
    rig.start()
    rig.range_m = 0.10
    rig.drive(0.3, mode=Mode.TURN_IN_PLACE, target=1.5, speed=0.0)
    assert rig.status.obstacle_stop
    assert (rig.driver.left, rig.driver.right) == (0.0, 0.0)


def test_manual_resume_after_obstacle():
    rig = Rig()
    rig.start()
    rig.range_m = 0.10
    rig.drive(0.3)
    assert rig.status.wait_reason == "OBSTACLE"
    rig.range_m = 1.0
    rig.drive(1.0)
    assert not rig.status.obstacle_stop
    assert rig.status.mode == NavMode.WAIT          # manual: still waiting
    yaw_ref = rig.core.yaw_reference
    rig.core.on_control("start", rig.t)
    assert rig.core.fsm.mode == NavMode.RUNNING
    assert rig.core.yaw_reference == yaw_ref        # same mission: reference kept


def test_auto_resume_after_obstacle():
    rig = Rig(obstacle_resume_mode=ResumeMode.AUTO)
    rig.start()
    rig.range_m = 0.10
    rig.drive(0.3)
    assert rig.status.mode == NavMode.WAIT
    rig.range_m = 0.18                              # inside the hysteresis band
    rig.drive(1.0)
    assert rig.status.mode == NavMode.WAIT
    rig.range_m = 1.0
    rig.drive(1.0)
    assert rig.status.mode == NavMode.RUNNING


def test_command_watchdog():
    rig = Rig()
    rig.start()
    rig.drive(0.2)
    rig.tick(0.6)                                   # no NavCommand for > 500 ms
    assert rig.status.wait_reason == "CMD_TIMEOUT"
    assert (rig.driver.left, rig.driver.right) == (0.0, 0.0)


def test_imu_watchdog():
    rig = Rig()
    rig.start()
    rig.imu = False
    rig.drive(0.2)
    assert rig.status.wait_reason == "IMU_TIMEOUT"


def test_ultrasonic_silence_and_invalid_readings():
    rig = Rig()
    rig.start()
    rig.us = False
    rig.drive(0.3)
    assert rig.status.wait_reason == "US_TIMEOUT"

    rig = Rig()
    rig.start()
    rig.range_m = math.inf                          # no echo: not a clear path
    rig.drive(0.3)
    assert rig.status.wait_reason == "US_TIMEOUT"


def test_motor_fault():
    rig = Rig()
    rig.start()
    rig.driver.fail = True
    rig.drive(0.1)
    assert rig.status.wait_reason == "MOTOR_FAULT"


def test_estop_and_reset():
    rig = Rig()
    rig.start()
    rig.drive(0.2)
    rig.core.on_control("estop", rig.t)
    assert (rig.driver.left, rig.driver.right) == (0.0, 0.0)
    rig.core.on_control("start", rig.t)
    assert rig.core.fsm.mode == NavMode.WAIT
    rig.core.on_control("reset", rig.t)
    rig.core.on_control("start", rig.t)
    assert rig.core.fsm.mode == NavMode.RUNNING


def test_start_mission_sets_yaw_reference_and_wait_keeps_it():
    rig = Rig()
    rig.tick(2.5)
    rig.rate_z = 1.0
    rig.tick(0.5)                                   # robot turned ~0.5 rad before the mission
    rig.rate_z = 0.0
    rig.tick(0.1)
    rig.core.on_control("start_mission", rig.t)
    assert rig.core.yaw == pytest.approx(0.0, abs=1e-6)
    rig.rate_z = 0.5
    rig.drive(1.0, mode=Mode.STOP)                  # rotated +0.5 rad (simulated)
    rig.rate_z = 0.0
    rig.core.on_control("stop", rig.t)
    rig.tick(0.5)
    assert rig.core.yaw == pytest.approx(0.5, abs=0.02)   # WAIT keeps yaw and bias
    rig.core.on_control("start", rig.t)
    assert rig.core.yaw == pytest.approx(0.5, abs=0.02)


def test_turn_in_place_output_sign():
    rig = Rig()
    rig.start()
    rig.drive(0.5, mode=Mode.TURN_IN_PLACE, target=math.radians(90), speed=0.0)
    assert rig.driver.right > 0.0 > rig.driver.left    # turn left (REP-103)


def test_unsafe_parameters_refused():
    with pytest.raises(ConfigError):
        NavigationCore(NavParams(safety=SafetyParams(v_max_real_mps=2.0)), FakeMotorDriver())


def test_failing_logger_does_not_break_the_safety_stop():
    def broken(_level, _message):
        raise ValueError("logger exploded")

    driver = FakeMotorDriver()
    core = NavigationCore(NavParams(), driver, broken)
    rig = Rig()
    rig.core, rig.driver = core, driver
    rig.start()
    rig.drive(0.5)
    core.on_range(0.1, 0.02, 4.0, rig.t)
    core.on_range(0.1, 0.02, 4.0, rig.t)
    assert (driver.left, driver.right) == (0.0, 0.0)
    assert core.fsm.wait_reason == "OBSTACLE"
