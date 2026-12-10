"""base_controller node with simulated motors and tachometers (no hardware, no other nodes).

The plant: each wheel turns at w = gain * pwm (first order lag), and the tachometer reports |w|.
"""

import math

import pytest
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Float64

DT = 0.02  # 50 Hz, the node's default rate


@pytest.fixture
def controller(monkeypatch):
    import rclpy

    from control import base_controller

    clock = [100.0]
    monkeypatch.setattr(base_controller.time, "monotonic", lambda: clock[0])
    rclpy.init()
    node = base_controller.BaseController()
    node.clock = clock
    yield node
    node.destroy_node()
    rclpy.shutdown()


def callbacks(node):
    return {s.topic_name: s.callback for s in node.subscriptions}


def cmd_vel(node, linear=0.0, angular=0.0):
    msg = Twist()
    msg.linear.x, msg.angular.z = float(linear), float(angular)
    callbacks(node)["/cmd_vel"](msg)


def simulate(node, seconds, linear=None, angular=0.0, gyro=None, gain=0.2, tau=0.05,
             tachometers=True):
    """Run the loop: send cmd_vel (if given), feed the tachometers from the simulated wheels."""
    wheel = {"left": 0.0, "right": 0.0}
    subs = callbacks(node)
    for _ in range(round(seconds / DT)):
        node.clock[0] += DT
        if linear is not None:
            cmd_vel(node, linear, angular)
        if tachometers:
            for side in wheel:
                subs[f"/wheel/{side}/angular_velocity"](Float64(data=abs(wheel[side])))
        if gyro is not None:
            msg = Vector3Stamped()
            msg.vector.z = float(gyro)
            subs["/imu/gyro"](msg)
        node._update()
        for side in wheel:
            wheel[side] += (gain * node.wheels[side]["pwm"] - wheel[side]) / tau * DT
    return wheel


def test_starts_stopped_and_disabled(controller):
    simulate(controller, 0.2)
    assert not controller.enabled
    assert all(w["pwm"] == 0.0 for w in controller.wheels.values())


def test_drives_straight_and_tracks_speed(controller):
    wheel = simulate(controller, 2.0, linear=0.3)      # 10 rad/s per wheel
    assert controller.enabled
    assert wheel["left"] == pytest.approx(10.0, abs=0.2)
    assert wheel["right"] == pytest.approx(10.0, abs=0.2)
    pose = controller.odometry.pose
    assert pose.x > 0.4 and pose.y == pytest.approx(0.0, abs=1e-6)


def test_backwards_uses_pwm_sign(controller):
    wheel = simulate(controller, 2.0, linear=-0.15)
    assert wheel["left"] == pytest.approx(-5.0, abs=0.2)
    assert controller.wheels["left"]["pwm"] < 0.0
    assert controller.odometry.pose.x < -0.1           # tachometers are unsigned, odom is not


def test_spin_in_place(controller):
    wheel = simulate(controller, 2.0, linear=0.0, angular=1.0)
    assert wheel["left"] == pytest.approx(-0.085 / 0.03, abs=0.1)
    assert wheel["right"] == pytest.approx(0.085 / 0.03, abs=0.1)
    assert controller.odometry.pose.theta > 1.0        # heading from the wheels (no IMU data)


def test_heading_from_gyro(controller):
    simulate(controller, 1.0, linear=0.2, gyro=0.5)    # wheels go straight, gyro says turning
    assert controller.odometry.pose.theta == pytest.approx(0.5, abs=0.05)


def test_cmd_vel_clamped(controller):
    cmd_vel(controller, linear=5.0, angular=-50.0)
    assert controller.limited_command() == (0.5, -3.0)


# --- live parameters and speed limit -----------------------------------------------------

def set_param(node, name, value):
    from rclpy.parameter import Parameter
    return node.set_parameters([Parameter(name, value=value)])[0]


def test_live_max_velocity(controller):
    simulate(controller, 2.0, linear=0.4)
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.4 / 0.03)
    assert set_param(controller, "max_linear_velocity", 0.2).successful
    simulate(controller, 1.0, linear=0.4)                # same command, new limit
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.2 / 0.03)


def test_live_parameter_out_of_range_rejected(controller):
    result = set_param(controller, "max_linear_velocity", -1.0)
    assert not result.successful
    assert controller.max_linear == 0.5


def test_startup_parameter_is_read_only(controller):
    assert not set_param(controller, "rate_hz", 10.0).successful


def test_live_pid_gains(controller):
    assert set_param(controller, "pid_kp", 7.5).successful
    assert set_param(controller, "max_pwm", 60.0).successful
    pid = controller.wheels["right"]["pid"]
    assert pid.kp == 7.5 and (pid.output_min, pid.output_max) == (-60.0, 60.0)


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
    assert controller.wheels["left"]["setpoint"] == pytest.approx(0.25 / 0.03)

    speed_limit(Float64(data=0.0))                       # stop, but stay enabled
    simulate(controller, 1.0, linear=0.4)
    assert controller.enabled and controller.wheels["left"]["pwm"] == 0.0

    speed_limit(Float64(data=250.0))                     # clamped to 100 %
    assert controller.speed_limit == 100.0


def test_cmd_vel_timeout_stops_and_disables(controller):
    simulate(controller, 1.0, linear=0.3)
    assert controller.wheels["left"]["pwm"] > 0.0
    simulate(controller, 0.6)                          # no more cmd_vel
    assert not controller.enabled
    assert all(w["pwm"] == 0.0 and w["setpoint"] == 0.0 for w in controller.wheels.values())


def test_tachometer_loss_stops(controller):
    simulate(controller, 1.0, linear=0.3)
    simulate(controller, 0.6, linear=0.3, tachometers=False)
    assert all(w["pwm"] == 0.0 for w in controller.wheels.values())
    assert all(w["pid"].integral == 0.0 for w in controller.wheels.values())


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
    assert msg.twist.twist.angular.z == pytest.approx(1.0, abs=0.1)
