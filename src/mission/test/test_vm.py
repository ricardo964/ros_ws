import math

import pytest
from sim_world import Sim

from mission.dsl.compiler import compile_source
from mission.vm import (MODE_HOLD_HEADING, MODE_STOP, MODE_TURN_IN_PLACE, Detection, MissionVM,
                        NavFeedback, State, Sub, TurnPlan, VmParams)

LANDMARKS = """
landmark INICIO  = aruco(id=0, heading=0,   tol=30)
landmark RETORNO = aruco(id=0, heading=180, tol=30)
landmark ESQ     = aruco(id=7, heading=90,  tol=25, rot=180)
"""


def fb(t, running=True, yaw=0.0, turn_done=False, reason="", ready=True):
    return NavFeedback(t, running, yaw, 0.0, turn_done, reason, False, 1.0, ready)


def running_vm(source, t=0.0):
    vm = MissionVM()
    assert vm.load(compile_source(LANDMARKS + source))
    vm.on_nav_state(fb(t, running=False, reason="IDLE"), t)
    vm.control("start", t)
    assert vm.tick(t).nav_controls == ["start_mission"]
    vm.on_nav_state(fb(t + 0.02), t + 0.02)
    assert vm.state == State.RUNNING
    return vm


# --- landmark assignment ---------------------------------------------------------------------

def test_same_id_assigned_by_heading():
    vm = running_vm("move RETORNO forward stop 0.6")
    vm.on_detections(0.03, [Detection(0, 2.0, 0.1, 0.0)], 0.03)      # id 0 straight ahead = INICIO
    assert vm.obs is None
    vm.on_nav_state(fb(0.05, yaw=math.pi - 0.2), 0.05)
    vm.on_detections(0.06, [Detection(0, 2.0, 0.1, 0.0)], 0.06)
    assert vm.obs is not None
    assert vm.obs.target_yaw == pytest.approx(math.pi - 0.1)


def test_rot_must_match():
    vm = running_vm("move ESQ forward stop 0.6")
    vm.on_nav_state(fb(0.05, yaw=math.pi / 2), 0.05)
    vm.on_detections(0.06, [Detection(7, 2.0, 0.0, 0.0)], 0.06)
    assert vm.obs is None
    vm.on_detections(0.07, [Detection(7, 2.0, 0.0, 180.0)], 0.07)
    assert vm.obs is not None


def test_smallest_bearing_wins():
    vm = running_vm("move INICIO forward stop 0.6")
    vm.on_detections(0.03, [Detection(0, 2.0, 0.3, 0.0), Detection(0, 3.0, -0.05, 0.0)], 0.03)
    assert vm.obs.distance == 3.0


def test_yaw_at_image_time_is_used():
    vm = running_vm("move INICIO forward stop 0.6")
    vm.on_nav_state(fb(0.10, yaw=0.0), 0.10)
    vm.on_nav_state(fb(0.12, yaw=0.3), 0.12)
    vm.on_detections(0.11, [Detection(0, 2.0, 0.1, 0.0)], 0.13)   # image taken at 0.11 s
    assert vm.obs.target_yaw == pytest.approx(0.1)


def test_size_rescales_distance():
    vm = MissionVM(VmParams(marker_size_m=0.193))
    vm.load(compile_source("landmark S = aruco(id=3, heading=0, size=0.10)\n"
                           "move S forward stop 0.3"))
    vm.on_nav_state(fb(0.0, running=False), 0.0)
    vm.control("start", 0.0)
    vm.on_nav_state(fb(0.02), 0.02)
    vm.on_detections(0.03, [Detection(3, 1.93, 0.0, 0.0)], 0.03)
    assert vm.obs.distance == pytest.approx(1.0)


# --- move sub-states -------------------------------------------------------------------------

def test_search_align_approach_arrive_turn():
    vm = running_vm("move INICIO forward stop 0.6 then turn +90")
    t = 0.02
    assert vm.sub == Sub.SEARCH
    t += 0.5
    vm.on_nav_state(fb(t, yaw=0.0), t)
    cmd = vm.tick(t).command
    assert cmd.mode == MODE_TURN_IN_PLACE            # searching: turn towards the heading
    vm.on_detections(t, [Detection(0, 2.0, 0.2, 0.0)], t)
    cmd = vm.tick(t).command
    assert vm.sub == Sub.ALIGN and cmd.mode == MODE_TURN_IN_PLACE
    assert cmd.target_yaw == pytest.approx(0.2)
    t += 0.03
    vm.on_nav_state(fb(t, yaw=0.2), t)
    vm.on_detections(t, [Detection(0, 2.0, 0.0, 0.0)], t)
    cmd = vm.tick(t).command
    assert vm.sub == Sub.APPROACH and cmd.mode == MODE_HOLD_HEADING
    assert cmd.forward_speed == pytest.approx(0.5)  # min(v_max, 1.0 * (2.0 - 0.6))
    vm.on_detections(t, [Detection(0, 0.8, 0.0, 0.0)], t)
    assert vm.tick(t).command.forward_speed == pytest.approx(0.2)
    vm.on_detections(t, [Detection(0, 0.75, 0.0, 0.0)], t)
    assert vm.tick(t).command.forward_speed == pytest.approx(0.15)   # saturated at v_min
    for _ in range(3):
        t += 0.03
        vm.on_detections(t, [Detection(0, 0.62, 0.0, 0.0)], t)
    assert vm.tick(t).command.mode == MODE_STOP
    assert vm.sub == Sub.ARRIVED
    t += 0.4
    vm.on_nav_state(fb(t, yaw=0.25), t)
    cmd = vm.tick(t).command
    assert vm.sub == Sub.TURN and cmd.mode == MODE_TURN_IN_PLACE
    assert cmd.target_yaw == pytest.approx(0.25 + math.pi / 2)   # from the yaw on arrival
    # a stale turn_done (computed before the target was sent) is not accepted
    vm.on_nav_state(fb(t, yaw=0.25 + math.pi / 2, turn_done=True), t)
    vm.tick(t)
    assert vm.sub == Sub.TURN
    t += 0.1
    vm.on_nav_state(fb(t, yaw=0.25 + math.pi / 2, turn_done=True), t)
    vm.tick(t)
    assert vm.state == State.DONE
    assert vm.tick(t).command.mode == MODE_STOP


def test_lost_landmark_slows_then_searches():
    vm = running_vm("move INICIO forward stop 0.6")
    t = 0.05
    vm.on_detections(t, [Detection(0, 2.0, 0.0, 0.0)], t)
    vm.tick(t)
    assert vm.sub == Sub.APPROACH
    full = vm.tick(t).command.forward_speed
    t += 0.5                                              # lost for 0.5 s < lost_timeout
    cmd = vm.tick(t).command
    assert cmd.mode == MODE_HOLD_HEADING and cmd.forward_speed == pytest.approx(full * 0.5)
    t += 0.6                                              # lost for 1.1 s
    vm.tick(t)
    assert vm.sub == Sub.SEARCH


def test_search_timeout_faults():
    vm = running_vm("move INICIO forward stop 0.6")
    t = 0.02
    while t < 31.0:
        t += 0.1
        vm.on_nav_state(fb(t, yaw=0.0, turn_done=True), t)
        result = vm.tick(t)
    assert vm.state == State.FAULT
    assert "not found" in vm.errors[0]
    assert "halt" in result.nav_controls or vm.outbox == []


# --- turns -----------------------------------------------------------------------------------

def test_turn_plan_splits_180_and_keeps_left():
    p = VmParams()
    plan = TurnPlan(0.0, math.pi, p, 0.0)
    assert len(plan.waypoints) == 2
    assert plan.current(0.0, 0.0) == pytest.approx(math.pi / 2)    # left first
    assert plan.current(math.radians(70), 0.1) == pytest.approx(math.pi)
    assert len(TurnPlan(0.0, math.radians(90), p, 0.0).waypoints) == 1


def test_nested_repeat_runs_every_instruction():
    sim = Sim("repeat 2 { turn 90 repeat 2 { turn -45 } }\nhalt")
    sim.run(2.5)
    sim.control("start")
    pcs = []

    def track(s):
        if not pcs or pcs[-1] != s.vm.pc:
            pcs.append(s.vm.pc)
        return s.vm.state in (State.DONE, State.FAULT)

    assert sim.run(60.0, track)
    assert sim.vm.state == State.DONE
    assert pcs == [-1, 0, 1, 2, 3, 4, 5, 6]      # -1 while STARTING
    assert sim.core.yaw == pytest.approx(0.0, abs=math.radians(3.0))   # +90 -90 +90 -90


def test_face_is_absolute():
    sim = Sim("turn 30\nface -90\nhalt")
    sim.run(2.5)
    sim.control("start")
    assert sim.run(30.0, lambda s: s.vm.state == State.DONE)
    assert math.degrees(sim.core.yaw) == pytest.approx(-90.0, abs=3.0)


def test_wait_instruction():
    sim = Sim("wait 1.5\nhalt")
    sim.run(2.5)
    sim.control("start")
    t0 = sim.t
    assert sim.run(5.0, lambda s: s.vm.state == State.DONE)
    assert sim.t - t0 == pytest.approx(1.5, abs=0.1)


# --- control ---------------------------------------------------------------------------------

def test_start_refused_by_navigation():
    vm = MissionVM()
    vm.load(compile_source("halt"))
    vm.on_nav_state(fb(0.0, running=False, reason="IDLE", ready=False), 0.0)
    vm.control("start", 0.0)
    assert vm.state == State.STARTING
    vm.on_nav_state(fb(1.0, running=False, reason="IDLE", ready=False), 1.0)
    vm.tick(3.5)
    assert vm.state == State.READY
    assert "did not start" in vm.errors[0] and "ready=False" in vm.errors[0]


def test_pause_resume_keeps_instruction():
    vm = running_vm("wait 5\nhalt")
    vm.tick(1.0)
    vm.tick(2.0)
    vm.control("pause", 2.0)
    assert vm.tick(2.0).nav_controls == ["pause"]
    vm.on_nav_state(fb(2.1, running=False, reason="MISSION_HALT"), 2.1)
    assert vm.state == State.PAUSED
    vm.tick(30.0)                                     # paused time does not count
    vm.control("resume", 30.0)
    assert vm.tick(30.0).nav_controls == ["start"]
    vm.on_nav_state(fb(30.1), 30.1)
    assert vm.state == State.RUNNING and vm.pc == 0
    vm.tick(31.0)
    assert vm.pc == 0
    vm.tick(34.5)
    assert vm.state == State.DONE


def test_estop_needs_stop_then_start():
    vm = running_vm("wait 5\nhalt")
    vm.control("estop", 1.0)
    assert vm.state == State.ESTOP
    assert vm.tick(1.0).nav_controls == ["estop"]
    vm.control("start", 1.5)
    assert vm.state == State.ESTOP and "e-stop" in vm.errors[0]
    vm.control("stop", 2.0)
    assert vm.tick(2.0).nav_controls == ["reset", "halt"]
    assert vm.state == State.READY


def test_blocked_by_navigation_then_resumed_from_align():
    vm = running_vm("move INICIO forward stop 0.6")
    vm.on_detections(0.05, [Detection(0, 2.0, 0.0, 0.0)], 0.05)
    vm.tick(0.05)
    assert vm.sub == Sub.APPROACH
    vm.on_nav_state(fb(0.1, running=False, reason="OBSTACLE"), 0.1)
    assert vm.state == State.BLOCKED and vm.pc == 0
    assert vm.tick(0.1).command.mode == MODE_STOP
    vm.on_detections(0.2, [Detection(0, 1.9, 0.0, 0.0)], 0.2)
    vm.control("resume", 0.25)
    assert vm.tick(0.25).nav_controls == ["start"]
    vm.on_nav_state(fb(0.3), 0.3)
    assert vm.state == State.RUNNING and vm.sub == Sub.ALIGN and vm.pc == 0


def test_blocked_resume_without_landmark_searches():
    vm = running_vm("move INICIO forward stop 0.6")
    vm.on_nav_state(fb(0.1, running=False, reason="OBSTACLE"), 0.1)
    vm.on_nav_state(fb(5.0), 5.0)                     # navigation resumed on its own (auto)
    assert vm.state == State.RUNNING and vm.sub == Sub.SEARCH


def test_estop_from_navigation():
    vm = running_vm("wait 5")
    vm.on_nav_state(fb(0.1, running=False, reason="ESTOP"), 0.1)
    assert vm.state == State.ESTOP


def test_load_refused_while_running():
    vm = running_vm("wait 5")
    assert not vm.load(compile_source("halt"))
    assert "stop" in vm.errors[0]


# --- stop band and loop ----------------------------------------------------------------------

def approach(vm, t, distance=2.0):
    """Drive a fresh move to APPROACH with the landmark straight ahead."""
    t += 0.5
    vm.on_nav_state(fb(t), t)
    vm.on_detections(t, [Detection(0, distance, 0.0, 0.0)], t)
    vm.tick(t)
    t += 0.03
    vm.on_nav_state(fb(t), t)
    vm.on_detections(t, [Detection(0, distance, 0.0, 0.0)], t)
    vm.tick(t)
    assert vm.sub == Sub.APPROACH
    return t


def test_stop_band_arrives_at_stop_plus_tol():
    vm = running_vm("move INICIO forward stop 0.5 tol 0.1")
    t = approach(vm, 0.02)
    for _ in range(3):
        t += 0.03
        vm.on_detections(t, [Detection(0, 0.59, 0.0, 0.0)], t)   # inside 0.5 +- 0.1
    vm.tick(t)
    assert vm.sub == Sub.ARRIVED


def test_stop_band_hysteresis_ignores_noise_at_the_edge():
    vm = running_vm("move INICIO forward stop 0.5 tol 0.1")
    t = approach(vm, 0.02)
    # noise around the band edge (0.60): 0.605 would reset a plain threshold
    for distance in (0.595, 0.605, 0.598):
        t += 0.03
        vm.on_detections(t, [Detection(0, distance, 0.0, 0.0)], t)
        assert vm.tick(t).command.forward_speed == 0.0
    assert vm.sub == Sub.ARRIVED


def test_stop_band_resets_beyond_the_hysteresis():
    vm = running_vm("move INICIO forward stop 0.5 tol 0.1")
    t = approach(vm, 0.02)
    for distance in (0.59, 0.65, 0.59, 0.59):     # 0.65 > 0.60 + 0.02: count starts again
        t += 0.03
        vm.on_detections(t, [Detection(0, distance, 0.0, 0.0)], t)
    vm.tick(t)
    assert vm.sub == Sub.APPROACH and vm.close_count == 2


def test_loop_jumps_back_forever():
    vm = running_vm("loop {\n  wait 0.5\n  turn 90\n}")
    t = 0.02
    starts = []
    for _ in range(2000):
        t += 0.01
        yaw = vm.plan.current(0.0, t) if vm.plan is not None else 0.0
        vm.on_nav_state(fb(t, yaw=yaw, turn_done=vm.sub == Sub.TURN), t)
        vm.tick(t)
        if not starts or starts[-1] != vm.pc:
            starts.append(vm.pc)
    assert vm.state == State.RUNNING
    assert starts[:5] == [0, 1, 0, 1, 0]          # never reaches the jump's index (2)
    assert vm.loops >= 2
