"""End-to-end without hardware: example.aru on the simulated robot, with an obstacle at 0.12 m
appearing in the middle of a move."""

import math
import os

import pytest
from sim_world import Sim

from mission.vm import State, Sub
from navigation.fsm import NavMode, ResumeMode

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "missions", "example.aru")


@pytest.fixture
def example_source():
    with open(EXAMPLE, encoding="utf-8") as handle:
        return handle.read()


def finished(sim):
    return sim.vm.state in (State.DONE, State.FAULT)


def start(sim):
    sim.run(2.5)                       # gyro calibration, robot still
    sim.control("start")
    assert sim.run(1.0, lambda s: s.vm.state == State.RUNNING)


def test_example_mission_end_to_end(example_source):
    sim = Sim(example_source)
    start(sim)
    visited = []

    def track(s):
        if not visited or visited[-1] != s.vm.pc:
            visited.append(s.vm.pc)
        return finished(s)

    assert sim.run(400.0, track)
    assert sim.vm.state == State.DONE, sim.vm.errors
    assert visited == list(range(9))
    assert sim.core.fsm.mode == NavMode.WAIT and sim.core.fsm.wait_reason == "MISSION_HALT"
    assert (sim.driver.left, sim.driver.right) == (0.0, 0.0)
    # ended at the west wall, 0.6 m from RETORNO, after the last about-turn
    assert sim.x == pytest.approx(-1.2 + 0.6, abs=0.08)


@pytest.mark.parametrize("resume_mode", [ResumeMode.MANUAL, ResumeMode.AUTO])
def test_obstacle_in_the_middle_of_a_move(example_source, resume_mode):
    sim = Sim(example_source, resume_mode=resume_mode)
    start(sim)
    # drive the first move (INICIO) until halfway
    assert sim.run(60.0, lambda s: s.x > 1.2)
    assert sim.vm.pc == 0 and sim.vm.sub == Sub.APPROACH
    assert sim.driver.left > 0.0 and sim.driver.right > 0.0

    stop_seen = []

    def check_same_cycle(s):
        # runs right after NavigationCore.on_range(), before the control loop
        if s.core.gate.obstacle_stop and not stop_seen:
            stop_seen.append((s.t, s.driver.left, s.driver.right, s.core.fsm.mode,
                              s.core.fsm.wait_reason))

    sim.on_range_hook = check_same_cycle
    sim.obstacle = 0.12
    x_at_obstacle = sim.x
    sim.run(1.0)
    t_stop, left, right, mode, reason = stop_seen[0]
    # PWM to 0 in the very callback that saw the obstacle
    assert (left, right) == (0.0, 0.0)
    assert mode == NavMode.WAIT and reason == "OBSTACLE"
    # the robot coasts only a few cm (motor lag) and every later command stays at 0
    assert sim.x - x_at_obstacle < 0.05
    assert all(cmd == (0.0, 0.0) for cmd in sim.driver.history[-90:])
    # the mission is blocked on the same instruction
    assert sim.vm.state == State.BLOCKED and sim.vm.blocked_reason == "OBSTACLE"
    assert sim.vm.pc == 0
    assert sim.core.status(sim.t).obstacle_stop

    # the obstacle goes away
    sim.obstacle = None
    if resume_mode == ResumeMode.MANUAL:
        sim.run(2.0)
        assert sim.vm.state == State.BLOCKED          # manual: waits for the operator
        assert sim.core.fsm.mode == NavMode.WAIT
        assert (sim.driver.left, sim.driver.right) == (0.0, 0.0)
        sim.control("resume")
    assert sim.run(3.0, lambda s: s.vm.state == State.RUNNING)
    assert sim.vm.pc == 0                              # same instruction, not skipped
    assert sim.vm.sub in (Sub.ALIGN, Sub.APPROACH)    # landmark visible: from ALIGN
    assert sim.run(400.0, finished)
    assert sim.vm.state == State.DONE, sim.vm.errors


def test_obstacle_during_turn_blocks_rotation(example_source):
    sim = Sim(example_source)
    start(sim)
    assert sim.run(60.0, lambda s: s.vm.sub == Sub.TURN)
    sim.run(0.3)
    sim.obstacle = 0.10
    sim.run(0.5)
    theta = sim.theta
    sim.run(1.0)
    assert sim.vm.state == State.BLOCKED
    assert sim.theta == pytest.approx(theta, abs=1e-3)   # in-place turns are blocked too
    sim.obstacle = None
    sim.run(1.0)
    sim.control("resume")
    assert sim.run(400.0, finished)
    assert sim.vm.state == State.DONE


def test_ultrasonic_failure_blocks_and_needs_manual_resume():
    source = ("landmark A = aruco(id=0, heading=0, tol=30)\n"
              "move A forward stop 0.6\nhalt")
    sim = Sim(source, resume_mode=ResumeMode.AUTO)
    start(sim)
    sim.run(3.0)
    sim.obstacle = math.inf                 # sensor stops seeing echoes
    sim.run(0.5)
    assert sim.core.fsm.wait_reason == "US_TIMEOUT"
    assert sim.vm.state == State.BLOCKED and sim.vm.blocked_reason == "US_TIMEOUT"
    sim.obstacle = None
    sim.run(2.0)
    assert sim.vm.state == State.BLOCKED    # even in auto mode
    sim.control("resume")
    assert sim.run(120.0, finished)
    assert sim.vm.state == State.DONE


def test_blocked_timeout_faults(example_source):
    sim = Sim(example_source)
    start(sim)
    sim.run(5.0)
    sim.obstacle = 0.1
    sim.run(31.0)
    assert sim.vm.state == State.FAULT
    assert "blocked" in sim.vm.errors[0]


def test_out_and_back_loops_forever():
    from sim_world import Marker
    path = os.path.join(os.path.dirname(__file__), "..", "missions", "out_and_back.aru")
    with open(path, encoding="utf-8") as handle:
        source = handle.read()
    markers = [Marker(0, 3.0, 0.0, math.pi),    # FRONT, east wall
               Marker(1, -1.2, 0.0, 0.0)]       # BACK, west wall
    sim = Sim(source, markers=markers)
    start(sim)
    arrivals = []

    def track(s):
        if s.vm.sub == Sub.ARRIVED and (not arrivals or arrivals[-1][0] != s.vm.pc):
            arrivals.append((s.vm.pc, s.x))
        return s.vm.loops >= 3 or finished(s)

    assert sim.run(600.0, track), (sim.vm.state, sim.vm.errors)
    assert sim.vm.state == State.RUNNING           # never ends on its own
    assert [pc for pc, _ in arrivals[:6]] == [0, 1, 0, 1, 0, 1]
    for pc, x in arrivals:
        # arrived within stop 0.60 +- 0.10 of the marker
        distance = 3.0 - x if pc == 0 else x + 1.2
        assert 0.50 - 0.03 <= distance <= 0.70 + 0.03, (pc, distance)
