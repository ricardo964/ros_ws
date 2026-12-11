"""Simulated world for the navigator node tests: a differential robot that cannot go through
boxes (it stops and its IMU sees a bump), and an ultrasonic sensor ray-cast against them."""

import math

from geometry_msgs.msg import Vector3, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Range

DT = 0.05            # 20 Hz, the node's default rate
SONAR_X = 0.08
ROBOT_RADIUS = 0.12


def make_navigator(monkeypatch, **overrides):
    import rclpy

    from navegacion import navigator as module

    clock = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    if not rclpy.ok():
        rclpy.init()
    overrides.setdefault("plan_in_background", False)
    node = module.Navigator(parameter_overrides=[Parameter(k, value=v)
                                                 for k, v in overrides.items()])
    node.clock = clock
    node.sim = {"x": 0.0, "y": 0.0, "theta": 0.0, "v": 0.0, "w": 0.0,
                "min_clearance": math.inf, "bumps": 0, "states": []}
    node.cmd_pub.publish = lambda msg: node.sim.update(v=msg.linear.x, w=msg.angular.z)
    original = node._set_state

    def record(state, reason=""):
        node.sim["states"].append(state)
        original(state, reason)

    node._set_state = record
    return node


def callbacks(node):
    return {s.topic_name: s.callback for s in node.subscriptions}


def send_odom(node):
    sim = node.sim
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = sim["x"], sim["y"]
    msg.pose.pose.orientation.z = math.sin(sim["theta"] / 2)
    msg.pose.pose.orientation.w = math.cos(sim["theta"] / 2)
    msg.twist.twist.linear.x, msg.twist.twist.angular.z = sim["v"], sim["w"]
    callbacks(node)["/odom"](msg)


def box_ray(x0, y0, theta, box, max_range=4.0):
    """Distance along theta from (x0, y0) to an axis-aligned box (slab method), or inf."""
    dx, dy = math.cos(theta), math.sin(theta)
    t0, t1 = 0.0, max_range
    for o, d, lo, hi in ((x0, dx, box[0], box[2]), (y0, dy, box[1], box[3])):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return math.inf
        else:
            a, b = (lo - o) / d, (hi - o) / d
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 if t0 <= t1 else math.inf


def sonar_distance(sim, boxes, min_range=0.02, visible=None):
    x0 = sim["x"] + SONAR_X * math.cos(sim["theta"])
    y0 = sim["y"] + SONAR_X * math.sin(sim["theta"])
    best = math.inf
    for k, box in enumerate(boxes):
        if visible is not None and not visible[k]:
            continue
        best = min(best, box_ray(x0, y0, sim["theta"], box))
    return best if best >= min_range else math.inf


def clearance(x, y, box):
    dx = max(box[0] - x, 0.0, x - box[2])
    dy = max(box[1] - y, 0.0, y - box[3])
    return math.hypot(dx, dy)


def run(node, seconds, boxes=(), sonar=None, until=("reached", "failed", "idle", "explored"),
        background=False):
    """Step the world: odom, sonar, node update, motion (blocked by boxes -> bump)."""
    subs = callbacks(node)
    sim = node.sim
    sonar = sonar or (lambda s: sonar_distance(s, boxes))
    for _ in range(round(seconds / DT)):
        node.clock[0] += DT
        send_odom(node)
        subs["/ultrasonic/range"](Range(range=float(sonar(sim))))
        node._update()
        if background:
            node.worker.wait_idle()
            node._update()
        theta = sim["theta"] + sim["w"] * DT
        x = sim["x"] + sim["v"] * math.cos(theta) * DT
        y = sim["y"] + sim["v"] * math.sin(theta) * DT
        sim["theta"] = theta
        if any(clearance(x, y, b) < ROBOT_RADIUS for b in boxes):
            sim["bumps"] += 1                      # the body hit a box: it does not move
            if "/imu/acc" in subs:
                subs["/imu/acc"](Vector3Stamped(vector=Vector3(x=-9.0)))
        else:
            sim["x"], sim["y"] = x, y
        for b in boxes:
            sim["min_clearance"] = min(sim["min_clearance"], clearance(sim["x"], sim["y"], b))
        if node.state in until:
            break


def send_target(node, x, y, angle):
    send_odom(node)
    callbacks(node)["/target"](Vector3(x=float(x), y=float(y), z=float(angle)))
