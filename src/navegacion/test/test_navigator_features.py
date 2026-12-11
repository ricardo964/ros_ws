"""navigator node: recoveries, goal snapping, rolling grid, bumps, sonar dropouts, camera
obstacles, exploration, controllers, background planning and the navigate_to action."""

import math
import threading

import numpy as np
import pytest
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty, Header

from navsim import callbacks, make_navigator, run, send_odom, send_target


@pytest.fixture
def factory(monkeypatch):
    import rclpy

    nodes = []

    def make(**overrides):
        node = make_navigator(monkeypatch, **overrides)
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def at_goal(node, x, y, tol=0.06):
    return math.hypot(node.sim["x"] - x, node.sim["y"] - y) <= tol


@pytest.mark.parametrize("planner,controller", [("dstar_lite", "rpp"), ("astar", "rpp"),
                                                ("dstar_lite", "dwa")])
def test_avoids_an_unknown_box_with_every_planner_and_controller(factory, planner, controller):
    node = factory(planner=planner, controller=controller)
    box = (0.6, -0.15, 0.8, 0.15)
    send_target(node, 1.5, 0.0, 0.0)
    run(node, 60.0, [box])
    assert node.state == "reached" and at_goal(node, 1.5, 0.0)
    assert node.sim["min_clearance"] > 0.08 and node.sim["bumps"] == 0


def test_background_planning(factory):
    node = factory(plan_in_background=True)
    send_target(node, 1.5, 0.0, 0.0)
    node.worker.wait_idle()
    run(node, 60.0, [(0.6, -0.15, 0.8, 0.15)], background=True)
    assert node.state == "reached" and at_goal(node, 1.5, 0.0)
    assert node.sim["bumps"] == 0


def test_goal_on_an_obstacle_is_moved_to_free_space(factory):
    node = factory()
    node.grid.set_occupied(1.0, 0.0)
    node._update_costs()
    send_target(node, 1.0, 0.0, 0.0)
    run(node, 30.0)
    assert node.state == "reached"
    assert 0.1 < math.hypot(node.sim["x"] - 1.0, node.sim["y"]) < 0.35


def test_enclosed_goal_fails_after_the_recoveries(factory):
    node = factory()
    walls = [(1.0, -0.55, 1.05, 0.55), (1.95, -0.55, 2.0, 0.55),     # closed square
             (1.0, 0.5, 2.0, 0.55), (1.0, -0.55, 2.0, -0.5)]         # around (1.5, 0)
    send_target(node, 1.5, 0.0, 0.0)
    run(node, 180.0, walls)
    assert node.state == "failed" and "no path" in node.reason
    assert "recovering" in node.sim["states"]
    assert node.recovery_count >= 3 and node.sim["bumps"] == 0


def test_blocked_robot_recovers_instead_of_failing(factory):
    """A box that appears right in front of the robot when it is already close."""
    node = factory()
    box = (0.35, -0.3, 0.45, 0.3)
    def sonar(sim):   # the sonar misses the box until the robot is 20 cm away
        from navsim import sonar_distance
        d = sonar_distance(sim, [box])
        return d if d < 0.2 else math.inf

    send_target(node, 1.5, 0.0, 0.0)
    run(node, 90.0, [box], sonar=sonar)
    assert node.state == "reached" and at_goal(node, 1.5, 0.0)


def test_rolling_grid_reaches_a_goal_beyond_the_initial_grid(factory):
    node = factory()
    send_target(node, 4.0, 0.0, 0.0)               # the 6 x 6 m grid ends at x = 3
    assert node.state == "following"
    assert node.grid.origin_x > -3.0                # moved to hold robot and goal
    run(node, 60.0)
    assert node.state == "reached" and at_goal(node, 4.0, 0.0)


def test_fixed_grid_rejects_a_goal_outside(factory):
    node = factory(rolling_grid=False)
    send_target(node, 4.0, 0.0, 0.0)
    assert node.state == "failed" and "outside" in node.reason


def test_goal_too_far_for_any_grid_fails(factory):
    node = factory()
    send_target(node, 10.0, 0.0, 0.0)
    assert node.state == "failed"


def test_sonar_dropout_does_not_drive_into_a_seen_obstacle(factory):
    """HC-SR04: no echo below 25 cm (inclined surface). The map remembers the box."""
    node = factory(rolling_grid=False)
    box = (0.6, -0.4, 0.7, 0.4)                    # wide: the plan must go around it

    def sonar(sim):
        from navsim import sonar_distance
        d = sonar_distance(sim, [box])
        return d if d > 0.25 else math.inf

    send_target(node, 1.5, 0.0, 0.0)
    run(node, 90.0, [box], sonar=sonar)
    assert node.sim["bumps"] == 0
    assert node.state == "reached"


def test_bump_marks_the_obstacle_and_goes_around(factory):
    """A box the sonar never sees (glass): the IMU feels the bump."""
    node = factory()
    box = (0.6, -0.1, 0.7, 0.1)
    send_target(node, 1.5, 0.0, 0.0)
    run(node, 120.0, [box], sonar=lambda sim: math.inf)
    assert node.sim["bumps"] >= 1
    assert node.state == "reached" and at_goal(node, 1.5, 0.0)


def cloud(points, frame="odom"):
    msg = PointCloud2()
    msg.header = Header(frame_id=frame)
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                  for k, n in enumerate("xyz")]
    msg.point_step, msg.row_step = 12, 12 * len(points)
    msg.is_dense = True
    msg.data = np.asarray(points, np.float32).tobytes()
    return msg


def test_camera_points_become_obstacles(factory):
    node = factory(camera_obstacles=True)
    send_odom(node)
    wall = [(0.81, y, z) for y in np.arange(-0.31, 0.31, 0.02) for z in (0.1, 0.12)]
    floor = [(0.5, 0.0, 0.0)] * 5                   # floor texture: not an obstacle
    callbacks(node)["/localization/map_points"](cloud(wall + floor))
    assert node.grid.extra[node.grid.world_to_cell(0.81, 0.01)[::-1]]
    assert not node.grid.extra[node.grid.world_to_cell(0.5, 0.0)[::-1]]
    callbacks(node)["/localization/map_points"](cloud(wall, frame="other"))   # ignored
    send_target(node, 1.5, 0.0, 0.0)
    run(node, 60.0, [(0.79, -0.3, 0.81, 0.3)], sonar=lambda sim: math.inf)  # sonar-invisible
    assert node.state == "reached" and node.sim["bumps"] == 0


def test_exploration_visits_frontiers_and_ends(factory):
    node = factory(explore_max_goals=4)
    room = [(-1.2, -1.2, 1.2, -1.1), (-1.2, 1.1, 1.2, 1.2),
            (-1.2, -1.2, -1.1, 1.2), (1.1, -1.2, 1.2, 1.2)]
    send_odom(node)
    for _ in range(3):
        run(node, 0.05, room)
    callbacks(node)["/navigation/explore"](Empty())
    run(node, 240.0, room, until=("explored",))
    assert node.state == "explored"
    assert 1 <= node.explore_goals <= 4
    assert node.sim["bumps"] == 0


def test_cancel_stops_exploration(factory):
    node = factory()
    send_odom(node)
    run(node, 0.1)
    callbacks(node)["/navigation/explore"](Empty())
    callbacks(node)["/navigation/cancel"](Empty())
    run(node, 1.0)
    assert not node.exploring and node.state in ("idle", "explored")


def test_nan_inputs_are_ignored(factory):
    node = factory()
    send_odom(node)
    callbacks(node)["/target"](Vector3(x=math.nan, y=0.0, z=0.0))
    assert node.state == "idle"
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.pose.pose.position.x = math.inf
    msg.pose.pose.orientation.w = 1.0
    callbacks(node)["/odom"](msg)
    assert math.isfinite(node.pose.x)


def test_new_goal_preempts_and_rotation_does_not_oscillate(factory):
    node = factory()
    send_target(node, 1.0, 0.0, 0.0)
    run(node, 1.0)
    send_target(node, 0.0, 0.0, math.pi)          # turn around in place
    run(node, 20.0)
    assert node.state == "reached"


class FakeGoalHandle:
    def __init__(self, request):
        self.request = request
        self.is_cancel_requested = False
        self.outcome = None
        self.feedback = []

    def succeed(self):
        self.outcome = "succeeded"

    def abort(self):
        self.outcome = "aborted"

    def canceled(self):
        self.outcome = "canceled"

    def publish_feedback(self, feedback):
        self.feedback.append(feedback)


def action_request(**kwargs):
    from navegacion_interfaces.action import NavigateTo
    request = NavigateTo.Goal()
    for k, v in kwargs.items():
        setattr(request, k, v)
    return request


def run_action(node, handle, seconds, cancel_after=None):
    result = {}
    thread = threading.Thread(target=lambda: result.update(r=node._execute_action(handle)))
    thread.start()
    elapsed = 0.0
    while thread.is_alive() and elapsed < seconds:
        run(node, 0.5, until=())
        elapsed += 0.5
        if cancel_after is not None and elapsed >= cancel_after:
            handle.is_cancel_requested = True
        thread.join(0.02)
    thread.join(5.0)
    return result["r"]


def test_action_reaches_the_goal(factory):
    pytest.importorskip("navegacion_interfaces")
    node = factory()
    send_odom(node)
    handle = FakeGoalHandle(action_request(x=0.8, y=0.3, theta=0.5, relative=True))
    result = run_action(node, handle, 60.0)
    assert handle.outcome == "succeeded" and result.success and result.message == "reached"
    assert handle.feedback and handle.feedback[0].distance_remaining > 0.0


def test_action_cancel_and_bad_requests(factory):
    pytest.importorskip("navegacion_interfaces")
    node = factory()
    send_odom(node)
    handle = FakeGoalHandle(action_request(x=1.5))
    result = run_action(node, handle, 30.0, cancel_after=1.0)
    assert handle.outcome == "canceled" and not result.success and node.sim["v"] == 0.0
    handle = FakeGoalHandle(action_request(x=1.0, frame_id="map"))
    assert node._execute_action(handle).message.startswith("frame")
    handle = FakeGoalHandle(action_request(x=math.nan))
    assert not node._execute_action(handle).success


def test_action_is_preempted_by_a_topic_goal(factory):
    pytest.importorskip("navegacion_interfaces")
    node = factory()
    send_odom(node)
    handle = FakeGoalHandle(action_request(x=1.5))
    result = {}
    thread = threading.Thread(target=lambda: result.update(r=node._execute_action(handle)))
    thread.start()
    run(node, 0.5, until=())
    send_target(node, 0.5, 0.0, 0.0)
    thread.join(5.0)
    assert handle.outcome == "aborted" and "preempted" in result["r"].message


# --- regressions found by adversarial testing --------------------------------------------

def test_background_planning_near_the_grid_edge(factory):
    """The first tick moves the grid (epoch change): the plan in flight must be re-requested."""
    node = factory(plan_in_background=True)
    node.sim["x"] = 2.3                               # within roll_margin of the edge
    send_target(node, 0.5, 0.0, 0.0)
    node.worker.wait_idle()
    run(node, 20.0, background=True)
    assert node.state == "reached" and at_goal(node, 2.8, 0.0)


def test_goal_does_not_drift_on_replans(factory):
    node = factory()
    walls = [(0.9, -1.0, 1.0, 1.0)]
    send_target(node, 0.98, 0.3, 0.0)                 # on the wall: snapped
    run(node, 40.0, walls)
    assert node.state == "reached"
    assert math.hypot(node.goal[0] - 0.98, node.goal[1] - 0.3) <= 0.3


def test_pose_jump_while_rotating_drives_back(factory):
    node = factory()
    send_target(node, 0.5, 0.0, math.pi / 2)
    while node.state != "rotating":
        run(node, 0.05, until=())
    node.sim["x"] += 0.5                              # localization correction
    run(node, 30.0)
    assert node.state == "reached" and at_goal(node, 0.5, 0.0)


def test_goal_limit_with_the_rolling_grid_is_consistent(factory):
    node = factory()
    send_target(node, 4.5, 0.0, 0.0)                  # 6 m grid, 1 m margins: max 4 m
    assert node.state == "failed"
    node2 = factory()
    send_target(node2, 4.0, 0.0, 0.0)
    run(node2, 60.0)
    assert node2.state == "reached"


def test_republished_goal_keeps_planning(factory):
    node = factory(plan_in_background=True, target_relative=False)
    for _ in range(40):
        send_target(node, 1.0, 0.0, 0.0)              # the same goal, 20 times a second
        run(node, 0.05, until=(), background=True)
    assert node.goal_id == 1 and node.state == "following"


def test_preempting_goal_stops_the_robot(factory):
    node = factory(plan_in_background=True)
    send_target(node, 1.0, 0.0, 0.0)
    node.worker.wait_idle()
    run(node, 1.0, until=(), background=True)
    assert node.sim["v"] > 0.0
    node.worker.plan_fn = lambda request: None       # the next plan never arrives
    node.worker.background = False
    send_target(node, 0.0, 1.0, 0.0)
    assert node.sim["v"] == 0.0


def test_malformed_point_cloud_is_ignored(factory):
    node = factory(camera_obstacles=True)
    send_odom(node)
    bad = cloud([(0.8, 0.0, 0.1)] * 4)
    bad.width = 100                                   # more points than data
    callbacks(node)["/localization/map_points"](bad)
    assert not node.grid.extra.any()


def test_repeated_bumps_give_up(factory):
    node = factory(max_bumps=2)
    send_target(node, 1.5, 0.0, 0.0)
    box = (0.4, -2.0, 0.5, 2.0)                       # invisible wall across the way
    run(node, 120.0, [box], sonar=lambda sim: math.inf)
    assert node.state == "failed" and "bumped" in node.reason
