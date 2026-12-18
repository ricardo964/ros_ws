import itertools

import pytest

from navigation.fsm import (Action, Event, FsmState, NavMode, Readiness, ResumeMode, step)

READY = Readiness(calibrated=True, imu_ok=True, us_ok=True, obstacle_stop=False)
RUNNING = FsmState(mode=NavMode.RUNNING, wait_reason="")
WAIT = FsmState()


def test_start_when_ready():
    r = step(WAIT, {Event.START}, READY)
    assert r.state.mode == NavMode.RUNNING
    assert Action.RESET_PID in r.actions


@pytest.mark.parametrize("readiness", [
    Readiness(False, True, True, False),
    Readiness(True, False, True, False),
    Readiness(True, True, False, False),
    Readiness(True, True, True, True),
])
def test_start_refused_when_not_ready(readiness):
    r = step(WAIT, {Event.START}, readiness)
    assert r.state.mode == NavMode.WAIT
    assert Action.STOP_MOTORS in r.actions
    assert "refused" in r.message


@pytest.mark.parametrize("event, reason", [
    (Event.ESTOP, "ESTOP"), (Event.OBSTACLE, "OBSTACLE"), (Event.IMU_TIMEOUT, "IMU_TIMEOUT"),
    (Event.US_TIMEOUT, "US_TIMEOUT"), (Event.CMD_TIMEOUT, "CMD_TIMEOUT"),
    (Event.MOTOR_FAULT, "MOTOR_FAULT"), (Event.HALT, "MISSION_HALT"),
])
def test_every_stop_event_goes_to_wait(event, reason):
    r = step(RUNNING, {event}, READY)
    assert r.state.mode == NavMode.WAIT
    assert r.state.wait_reason == reason
    assert r.actions[:2] == (Action.STOP_MOTORS, Action.RESET_PID)


def test_priority_among_simultaneous_events():
    order = [Event.ESTOP, Event.OBSTACLE, Event.IMU_TIMEOUT, Event.US_TIMEOUT,
             Event.CMD_TIMEOUT, Event.MOTOR_FAULT, Event.HALT]
    for a, b in itertools.combinations(order, 2):   # a has priority over b
        r = step(RUNNING, {b, a, Event.START}, READY)
        assert r.state.wait_reason == step(RUNNING, {a}, READY).state.wait_reason


def test_running_ignores_start_and_clear():
    r = step(RUNNING, {Event.START, Event.OBSTACLE_CLEARED, Event.ESTOP_RESET}, READY)
    assert r.state == RUNNING
    assert r.actions == ()


def test_estop_latches_until_reset():
    r = step(RUNNING, {Event.ESTOP}, READY)
    assert r.state.estop_latched
    r2 = step(r.state, {Event.START}, READY)
    assert r2.state.mode == NavMode.WAIT and "e-stop" in r2.message
    r3 = step(r2.state, {Event.ESTOP_RESET}, READY)
    assert not r3.state.estop_latched and r3.state.wait_reason == "IDLE"
    assert step(r3.state, {Event.START}, READY).state.mode == NavMode.RUNNING


def test_estop_in_wait_latches():
    r = step(WAIT, {Event.ESTOP}, READY)
    assert r.state.estop_latched and r.state.wait_reason == "ESTOP"


def test_obstacle_manual_resume_needs_start():
    blocked = step(RUNNING, {Event.OBSTACLE}, READY, ResumeMode.MANUAL).state
    assert not blocked.auto_resume_pending
    r = step(blocked, {Event.OBSTACLE_CLEARED}, READY, ResumeMode.MANUAL)
    assert r.state.mode == NavMode.WAIT
    assert step(r.state, {Event.START}, READY).state.mode == NavMode.RUNNING


def test_obstacle_auto_resume():
    blocked = step(RUNNING, {Event.OBSTACLE}, READY, ResumeMode.AUTO).state
    assert blocked.auto_resume_pending
    still = Readiness(True, True, True, obstacle_stop=True)
    assert step(blocked, {Event.OBSTACLE}, still, ResumeMode.AUTO).state.mode == NavMode.WAIT
    r = step(blocked, {Event.OBSTACLE_CLEARED}, READY, ResumeMode.AUTO)
    assert r.state.mode == NavMode.RUNNING


@pytest.mark.parametrize("event", [Event.US_TIMEOUT, Event.IMU_TIMEOUT, Event.HALT,
                                   Event.MOTOR_FAULT])
def test_faults_cancel_auto_resume(event):
    blocked = step(RUNNING, {Event.OBSTACLE}, READY, ResumeMode.AUTO).state
    r = step(blocked, {event}, READY, ResumeMode.AUTO)
    assert not r.state.auto_resume_pending
    r2 = step(r.state, {Event.OBSTACLE_CLEARED}, READY, ResumeMode.AUTO)
    assert r2.state.mode == NavMode.WAIT


def test_timeouts_never_auto_resume():
    stopped = step(RUNNING, {Event.US_TIMEOUT}, READY, ResumeMode.AUTO).state
    r = step(stopped, {Event.OBSTACLE_CLEARED}, READY, ResumeMode.AUTO)
    assert r.state.mode == NavMode.WAIT


def test_wait_always_stops_motors():
    r = step(WAIT, set(), READY)
    assert r.actions == (Action.STOP_MOTORS,)
