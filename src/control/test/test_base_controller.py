"""base_controller node with a simulated robot and IMU (no hardware, no other nodes).

The plant: each wheel turns at w = gain * pwm (first order lag), with mismatched motors
(the right one weaker), and the robot moves with the real wheel speeds. The IMU reports the
real yaw rate (imu/gyro z) and heading (imu/orientation_euler z). There are no tachometers.
"""

import math

import pytest
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Float64

DT = 0.02  # 50 Hz, the node's default rate
R, L = 0.03, 0.17
MATCHED = {"left": 0.2, "right": 0.2}        # 0.2 rad/s per % = 1 / feedforward_gain (5)
MISMATCHED = {"left": 0.2, "right": 0.17}    # right motor 15 % weaker


@pytest.fixture
def controller(monkeypatch):
    import rclpy

    from control import base_controller

    clock = [100.0]
    monkeypatch.setattr(base_controller.time, "monotonic", lambda: clock[0])
    rclpy.init()
    node = base_controller.BaseController()
    node.clock = clock
    node.robot = {"x": 0.0, "y": 0.0, "theta": 0.0, "left": 0.0, "right": 0.0}
    yield node
    node.destroy_node()
    rclpy.shutdown()


def callbacks(node):
    return {s.topic_name: s.callback for s in node.subscriptions}


def cmd_vel(node, linear=0.0, angular=0.0):
    msg = Twist()
    msg.linear.x, msg.angular.z = float(linear), float(angular)
    callbacks(node)["/cmd_vel"](msg)


def vector(z):
    msg = Vector3Stamped()
    msg.vector.z = float(z)
    return msg


def simulate(node, seconds, linear=None, angular=0.0, gains=MATCHED, imu=True, tau=0.05):
    """Run the loop: send cmd_vel (if given) and the IMU readings of the simulated robot."""
    robot = node.robot
    subs = callbacks(node)
    for _ in range(round(seconds / DT)):
        node.clock[0] += DT
        if linear is not None:
            cmd_vel(node, linear, angular)
        yaw_rate = R * (robot["right"] - robot["left"]) / L
        if imu:
            subs["/imu/gyro"](vector(yaw_rate))
            subs["/imu/orientation_euler"](vector(math.atan2(math.sin(robot["theta"]),
                                                             math.cos(robot["theta"]))))
        node._update()
        for side in ("left", "right"):
            robot[side] += (gains[side] * node.wheels[side]["pwm"] - robot[side]) / tau * DT
        v = R * (robot["right"] + robot["left"]) / 2
        robot["theta"] += yaw_rate * DT
        robot["x"] += v * math.cos(robot["theta"]) * DT
        robot["y"] += v * math.sin(robot["theta"]) * DT
    return robot


def test_starts_stopped_and_disabled(controller):
    simulate(controller, 0.2)
    assert not controller.enabled
    assert all(w["pwm"] == 0.0 for w in controller.wheels.values())


def test_feed_forward_pwm(controller):
    simulate(controller, 2.0, linear=0.3, imu=False)    # 10 rad/s per wheel, open loop
    assert controller.wheels["left"]["pwm"] == pytest.approx(50.0)   # 5 %/(rad/s) * 10
    assert controller.wheels["right"]["pwm"] == pytest.approx(50.0)
    assert controller.wheels["left"]["setpoint"] == pytest.approx(10.0)


def test_mismatched_motors_curve_without_gyro(controller):
    robot = simulate(controller, 3.0, linear=0.3, gains=MISMATCHED, imu=False)
    assert robot["theta"] < -0.3                         # weaker right motor: turns right


def test_gyro_keeps_mismatched_motors_straight(controller):
    robot = simulate(controller, 3.0, linear=0.3, gains=MISMATCHED)
    theta = robot["theta"]
    assert abs(theta) < 0.08          # PI on the yaw rate: offset ~ disturbance / yaw_ki
    robot = simulate(controller, 3.0, linear=0.3, gains=MISMATCHED)
    assert robot["theta"] == pytest.approx(theta, abs=0.01)   # ...but it no longer turns
    # the correction pushes the weaker (right) wheel harder
    assert controller.wheels["right"]["pwm"] > controller.wheels["left"]["pwm"]


def test_odometry_heading_from_imu_position_from_command(controller):
    robot = simulate(controller, 2.0, linear=0.2, angular=0.5)
    pose = controller.odometry.pose
    assert pose.theta == pytest.approx(robot["theta"], abs=0.02)   # IMU heading (1 step late)
    assert pose.x == pytest.approx(robot["x"], abs=0.03)           # commanded speed ~ real
    assert pose.y == pytest.approx(robot["y"], abs=0.03)


def test_odometry_heading_from_command_without_imu(controller):
    simulate(controller, 1.0, linear=0.0, angular=1.0, imu=False)
    assert controller.odometry.pose.theta == pytest.approx(1.0, abs=0.1)


def test_spin_in_place(controller):
    robot = simulate(controller, 1.5, linear=0.0, angular=1.0)
    assert controller.wheels["left"]["pwm"] < 0.0 < controller.wheels["right"]["pwm"]
    assert abs(robot["x"]) < 0.01 and robot["theta"] > 1.0


def test_cmd_vel_clamped(controller):
    cmd_vel(controller, linear=5.0, angular=-50.0)
    assert controller.limited_command() == (0.5, -3.0)


def test_cmd_vel_timeout_stops_and_disables(controller):
    simulate(controller, 1.0, linear=0.3)
    assert controller.wheels["left"]["pwm"] > 0.0
    simulate(controller, 0.6)                          # no more cmd_vel
    assert not controller.enabled
    assert all(w["pwm"] == 0.0 and w["setpoint"] == 0.0 for w in controller.wheels.values())
    assert controller.yaw_pid.integral == 0.0


def test_setpoint_ramp(controller):
    simulate(controller, DT, linear=0.3)
    # 40 rad/s^2 * 0.02 s = 0.8 rad/s per cycle (first cycle has no dt)
    assert controller.wheels["left"]["setpoint"] <= 0.8 + 1e-9
    simulate(controller, 1.0, linear=0.3)
    assert controller.wheels["left"]["setpoint"] == pytest.approx(10.0)


def test_odometry_message(controller):
    published = []
    controller.odom_pub.publish = published.append
    simulate(controller, 1.0, linear=0.0, angular=1.0)
    msg = published[-1]
    assert msg.header.frame_id == "odom" and msg.child_frame_id == "base_link"
    theta = 2 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
    assert theta == pytest.approx(controller.odometry.pose.theta)
    assert msg.twist.twist.angular.z == pytest.approx(1.0, abs=0.1)   # gyro


# --- live parameters and speed limit -----------------------------------------------------

def set_param(node, name, value):
    from rclpy.parameter import Parameter
    return node.set_parameters([Parameter(name, value=value)])[0]


def test_live_max_velocity(controller):
    simulate(controller, 2.0, linear=0.4)
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.4 / R)
    assert set_param(controller, "max_linear_velocity", 0.2).successful
    simulate(controller, 1.0, linear=0.4)                # same command, new limit
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.2 / R)


def test_live_parameter_out_of_range_rejected(controller):
    assert not set_param(controller, "max_linear_velocity", -1.0).successful
    assert controller.max_linear == 0.5


def test_startup_parameter_is_read_only(controller):
    assert not set_param(controller, "rate_hz", 10.0).successful


def test_live_gains(controller):
    assert set_param(controller, "yaw_kp", 3.5).successful
    assert set_param(controller, "yaw_max_correction", 1.0).successful
    assert set_param(controller, "feedforward_offset", 12.0).successful
    assert controller.yaw_pid.kp == 3.5
    assert (controller.yaw_pid.output_min, controller.yaw_pid.output_max) == (-1.0, 1.0)
    simulate(controller, 2.0, linear=0.3, imu=False)
    assert controller.wheels["left"]["pwm"] == pytest.approx(62.0)   # 5 * 10 + 12


def test_live_geometry_keeps_pose(controller):
    simulate(controller, 1.0, linear=0.3)
    x = controller.odometry.pose.x
    assert set_param(controller, "wheel_separation", 0.18).successful
    assert controller.odometry.kinematics.wheel_separation == 0.18
    assert controller.odometry.pose.x == x


def test_speed_limit_topic(controller):
    speed_limit = callbacks(controller)["/control/speed_limit"]
    speed_limit(Float64(data=50.0))
    cmd_vel(controller, linear=1.0, angular=10.0)
    assert controller.limited_command() == pytest.approx((0.25, 1.5))   # 50 % of 0.5 and 3.0
    simulate(controller, 1.0, linear=0.4)
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.25 / R)

    speed_limit(Float64(data=0.0))                       # stop, but stay enabled
    simulate(controller, 1.0, linear=0.4)
    assert controller.enabled and controller.wheels["left"]["pwm"] == 0.0

    speed_limit(Float64(data=250.0))                     # clamped to 100 %
    assert controller.speed_limit == 100.0
