import math
import struct

import pytest

from sensores.filters import MahonyFilter
from sensores.mpu6050 import GRAVITY, parse_sample
from sensores.rotations import (euler_from_quaternion, lever_arm_compensation,
                                matrix_from_quaternion, matrix_from_rpy, quaternion_from_rpy,
                                rotate)

G = GRAVITY
MOUNT = matrix_from_rpy(math.pi / 2, 0.0, 0.0)


def approx_vec(v, expected, abs_tol=1e-6):
    return all(a == pytest.approx(e, abs=abs_tol) for a, e in zip(v, expected))


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# --- driver ------------------------------------------------------------------------------

def test_parse_sample_units():
    raw = struct.pack(">7h", 8192, 0, -8192, 0, 655, 0, -655)  # ±4 g / ±500 °/s scales
    acc, gyro, temp = parse_sample(raw, 8192.0, 65.5)
    assert approx_vec(acc, (G, 0.0, -G))
    assert approx_vec(gyro, (math.radians(10), 0.0, math.radians(-10)))
    assert temp == pytest.approx(36.53)


# --- mounting: sensor x forward, y up, z right -> robot x forward, y left, z up ----------

def test_mount_maps_sensor_axes_to_robot_axes():
    assert approx_vec(rotate(MOUNT, (1, 0, 0)), (1, 0, 0))    # forward stays forward
    assert approx_vec(rotate(MOUNT, (0, 1, 0)), (0, 0, 1))    # sensor y (up) -> robot z
    assert approx_vec(rotate(MOUNT, (0, 0, 1)), (0, -1, 0))   # sensor z (right) -> robot -y


# --- Mahony ------------------------------------------------------------------------------

def test_mahony_flat_at_rest_is_identity():
    mahony = MahonyFilter(kp=1.0)
    for _ in range(100):
        q = mahony.update((0, 0, 0), (0, 0, G), 1 / 150)
    assert approx_vec(q, (1, 0, 0, 0))


def test_mahony_initializes_from_tilt():
    mahony = MahonyFilter()
    roll = math.radians(20)
    q = mahony.update((0, 0, 0), (0, G * math.sin(roll), G * math.cos(roll)), 1 / 150)
    # the estimated "up" seen in the body frame matches the accelerometer
    up_body = matrix_from_quaternion(q)[2]  # R^T * z_world = third row of R
    assert approx_vec(up_body, (0, math.sin(roll), math.cos(roll)), 1e-3)


def test_mahony_converges_from_wrong_start():
    mahony = MahonyFilter(kp=2.0)
    mahony.initialize((G, 0, 0))  # starts believing it is pitched -90°
    for _ in range(3000):
        q = mahony.update((0, 0, 0), (0, 0, G), 1 / 150)
    assert matrix_from_quaternion(q)[2][2] == pytest.approx(1.0, abs=1e-3)


def test_mahony_integrates_yaw():
    mahony = MahonyFilter(kp=1.0)
    for _ in range(150):  # 1 s at 0.5 rad/s about z
        q = mahony.update((0, 0, 0.5), (0, 0, G), 1 / 150)
    assert yaw_of(q) == pytest.approx(0.5, abs=1e-3)


# --- node with a simulated MPU-6050 ------------------------------------------------------

class FakeMPU:
    sample = ((0.0, G, 0.0), (0.0, 0.0, 0.0), 25.0)

    def __init__(self, *args, **kwargs):
        self.who_am_i = 0x68

    def read(self):
        return FakeMPU.sample

    def close(self):
        pass


@pytest.fixture
def imu_node(monkeypatch):
    import rclpy
    from rclpy.parameter import Parameter
    from sensores import imu

    monkeypatch.setattr(imu, "MPU6050", FakeMPU)
    rclpy.init()
    node = imu.Imu(parameter_overrides=[Parameter("calibration_samples", value=0)])
    node.outputs = {}
    for name in ("raw_acc", "raw_gyro", "acc", "gyro", "orientation_euler"):
        node.vector_publishers[name] = _Recorder(node.outputs, name)
    node.orientation_publisher = _Recorder(node.outputs, "orientation")
    yield node
    node.destroy_node()
    rclpy.shutdown()


class _Recorder:
    def __init__(self, outputs, name):
        self.outputs, self.name = outputs, name

    def publish(self, msg):
        self.outputs[self.name] = msg


def _run(node, steps, rate_hz=150.0, monkeypatch=None):
    import sensores.imu as imu
    clock = [100.0]

    def fake_monotonic():
        clock[0] += 1.0 / rate_hz
        return clock[0]

    monkeypatch.setattr(imu.time, "monotonic", fake_monotonic)
    for _ in range(steps):
        node._update()


def test_node_flat_at_rest(imu_node, monkeypatch):
    FakeMPU.sample = ((0.0, G, 0.0), (0.0, 0.0, 0.0), 25.0)  # gravity reaction on sensor +y (up)
    _run(imu_node, 50, monkeypatch=monkeypatch)
    q = imu_node.outputs["orientation"].quaternion
    assert approx_vec((q.w, q.x, q.y, q.z), (1, 0, 0, 0))
    acc = imu_node.outputs["acc"].vector
    assert approx_vec((acc.x, acc.y, acc.z), (0, 0, 0))
    raw = imu_node.outputs["raw_acc"]
    assert raw.header.frame_id == "imu_link" and raw.vector.y == pytest.approx(G)


def test_node_turning_in_place(imu_node, monkeypatch):
    omega = 2.0
    # robot turning left about z (= sensor y) at omega; the IMU is on the z axis (0, 0, 0.07),
    # parallel to the rotation, so there is no centripetal acceleration
    FakeMPU.sample = ((0.0, G, 0.0), (0.0, omega, 0.0), 25.0)
    _run(imu_node, 150, monkeypatch=monkeypatch)
    acc = imu_node.outputs["acc"].vector
    assert approx_vec((acc.x, acc.y, acc.z), (0, 0, 0), 1e-3)
    gyro = imu_node.outputs["gyro"].vector
    assert approx_vec((gyro.x, gyro.y, gyro.z), (0, 0, omega), 1e-3)
    euler = imu_node.outputs["orientation_euler"]
    assert euler.header.frame_id == "odom"
    assert approx_vec((euler.vector.x, euler.vector.y, euler.vector.z),
                      (0, 0, omega * 149 / 150), 1e-2)


def test_node_orientation_tf_rotation_only_and_rate_limited(imu_node, monkeypatch):
    sent = []
    imu_node.orientation_tf_broadcaster = type("B", (), {"sendTransform": lambda _, tf:
                                                         sent.append(tf)})()
    FakeMPU.sample = ((0.0, G, 0.0), (0.0, 2.0, 0.0), 25.0)
    _run(imu_node, 150, monkeypatch=monkeypatch)    # 1 s at 150 Hz -> 30 transforms at 30 Hz
    assert 28 <= len(sent) <= 31
    tf = sent[-1]
    assert (tf.header.frame_id, tf.child_frame_id) == ("odom", "base_link")
    t = tf.transform.translation
    assert (t.x, t.y, t.z) == (0.0, 0.0, 0.0)
    q = imu_node.outputs["orientation"].quaternion
    r = tf.transform.rotation
    assert approx_vec((r.w, r.x, r.y, r.z), (q.w, q.x, q.y, q.z), 0.05)


# --- Euler angles and lever arm ----------------------------------------------------------

@pytest.mark.parametrize("rpy", [(0.1, -0.2, 0.3), (-1.0, 0.5, 3.0), (0.0, 0.0, -2.5)])
def test_euler_round_trip(rpy):
    assert approx_vec(euler_from_quaternion(quaternion_from_rpy(*rpy)), rpy)


def test_lever_arm_removes_centripetal_when_rolling():
    omega, r = 2.0, (0.0, 0.0, 0.07)
    # rolling about x at omega: the IMU 7 cm above the axis feels -omega^2 * 0.07 on z
    measured = (0.0, 0.0, G - omega ** 2 * 0.07)
    assert approx_vec(lever_arm_compensation(measured, (omega, 0, 0), (0, 0, 0), r), (0, 0, G))


def test_lever_arm_removes_tangential_when_pitch_accelerates():
    alpha, r = 3.0, (0.0, 0.0, 0.07)
    # angular acceleration about y: the IMU above the axis is pushed forward by alpha * 0.07
    measured = (alpha * 0.07, 0.0, G)
    assert approx_vec(lever_arm_compensation(measured, (0, 0, 0), (0, alpha, 0), r), (0, 0, G))
