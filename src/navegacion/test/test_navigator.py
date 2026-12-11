"""navigator node end to end: simulated robot (cmd_vel -> pose -> odom) and ultrasonic sensor
ray-cast against a box the navigator does not know about."""

import math

import pytest
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Empty

DT = 0.05  # 20 Hz, the node's default rate
SONAR_X = 0.08


@pytest.fixture
def navigator(monkeypatch):
    import rclpy

    from navegacion import navigator as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    rclpy.init()
    node = module.Navigator(parameter_overrides=[Parameter("plan_in_background", value=False)])
    node.clock = clock
    node.sim = {"x": 0.0, "y": 0.0, "theta": 0.0, "v": 0.0, "w": 0.0, "min_clearance": math.inf}
    node.cmd_pub.publish = lambda msg: node.sim.update(v=msg.linear.x, w=msg.angular.z)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def callbacks(node):
    return {s.topic_name: s.callback for s in node.subscriptions}


def send_odom(node):
    sim = node.sim
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = sim["x"], sim["y"]
    msg.pose.pose.orientation.z = math.sin(sim["theta"] / 2)
    msg.pose.pose.orientation.w = math.cos(sim["theta"] / 2)
    callbacks(node)["/odom"](msg)


def sonar_distance(sim, box):
    """Distance along the robot's heading from the sensor to an axis-aligned box (or inf)."""
    x0 = sim["x"] + SONAR_X * math.cos(sim["theta"])
    y0 = sim["y"] + SONAR_X * math.sin(sim["theta"])
    for k in range(1, 800):
        d = k * 0.005
        if d > 4.0:
            break
        x, y = x0 + d * math.cos(sim["theta"]), y0 + d * math.sin(sim["theta"])
        if box and box[0] <= x <= box[2] and box[1] <= y <= box[3]:
            return d
    return math.inf


def clearance(sim, box):
    """Distance from the robot centre to the box."""
    dx = max(box[0] - sim["x"], 0.0, sim["x"] - box[2])
    dy = max(box[1] - sim["y"], 0.0, sim["y"] - box[3])
    return math.hypot(dx, dy)


def run(node, seconds, box=None):
    subs = callbacks(node)
    sim = node.sim
    for _ in range(round(seconds / DT)):
        node.clock[0] += DT
        send_odom(node)
        subs["/ultrasonic/range"](Range(range=sonar_distance(sim, box)))
        node._update()
        sim["theta"] += sim["w"] * DT
        sim["x"] += sim["v"] * math.cos(sim["theta"]) * DT
        sim["y"] += sim["v"] * math.sin(sim["theta"]) * DT
        if box:
            sim["min_clearance"] = min(sim["min_clearance"], clearance(sim, box))
        if node.state in ("reached", "failed", "idle"):
            break


def send_target(node, x, y, angle):
    send_odom(node)
    callbacks(node)["/target"](Vector3(x=float(x), y=float(y), z=float(angle)))


def test_ignores_target_without_odom(navigator):
    callbacks(navigator)["/target"](Vector3(x=1.0))
    assert navigator.state == "idle"


def test_reaches_a_free_goal_with_heading(navigator):
    send_target(navigator, 1.0, 0.5, math.pi / 2)
    assert navigator.state == "following"
    run(navigator, 30.0)
    sim = navigator.sim
    assert navigator.state == "reached"
    assert math.hypot(sim["x"] - 1.0, sim["y"] - 0.5) <= 0.06
    assert abs(sim["theta"] - math.pi / 2) <= 0.06


def test_target_is_relative_to_the_robot(navigator):
    navigator.sim.update(x=1.0, y=1.0, theta=math.pi / 2)
    send_target(navigator, 0.5, 0.0, 0.0)          # 0.5 m ahead = +y in odom
    assert navigator.goal == pytest.approx((1.0, 1.5, math.pi / 2))


def test_avoids_an_unknown_obstacle(navigator):
    box = (0.6, -0.15, 0.8, 0.15)                   # 20 x 30 cm box on the straight line
    send_target(navigator, 1.5, 0.0, 0.0)
    run(navigator, 60.0, box)
    sim = navigator.sim
    assert navigator.state == "reached"
    assert math.hypot(sim["x"] - 1.5, sim["y"]) <= 0.06
    assert sim["min_clearance"] > 0.08               # never touched it (robot radius 0.12)
    assert any(navigator.grid.is_occupied(i, j) for i in range(navigator.grid.width)
               for j in range(navigator.grid.height))


def test_goal_outside_the_grid_fails(navigator):
    send_target(navigator, 10.0, 0.0, 0.0)
    assert navigator.state == "failed"


def test_goal_pose_absolute_and_cancel(navigator):
    send_odom(navigator)
    msg = PoseStamped()
    msg.header.frame_id = "odom"
    msg.pose.position.x = 1.0
    msg.pose.orientation.w = 1.0
    callbacks(navigator)["/goal_pose"](msg)
    assert navigator.state == "following"
    run(navigator, 1.0)
    callbacks(navigator)["/navigation/cancel"](Empty())
    assert navigator.state == "idle" and navigator.sim["v"] == 0.0
