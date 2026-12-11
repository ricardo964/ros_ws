"""visual_localizer node: image conversion and the ROS plumbing (rendered images, no camera)."""

import math
import os
import sys

import numpy as np
import pytest
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(__file__))
import sim  # noqa: E402

from localizacion.geometry import camera_extrinsic, camera_pose  # noqa: E402
from localizacion.visual_localizer import image_to_gray  # noqa: E402


def image_msg(array, encoding):
    msg = Image()
    msg.height, msg.width = array.shape[:2]
    msg.encoding = encoding
    msg.step = array.strides[0]
    msg.data = array.tobytes()
    return msg


def test_image_to_gray_encodings():
    gray = (np.arange(6 * 8, dtype=np.uint8).reshape(6, 8) * 5)
    assert np.array_equal(image_to_gray(image_msg(gray, "mono8")), gray)
    rgb = np.dstack([gray, gray, gray])
    assert np.array_equal(image_to_gray(image_msg(rgb, "rgb8")), gray)
    assert np.array_equal(image_to_gray(image_msg(np.dstack([rgb, gray]), "bgra8")), gray)
    yuyv = np.zeros((6, 16), np.uint8)
    yuyv[:, 0::2] = gray                       # Y U Y V
    assert np.array_equal(image_to_gray(image_msg(yuyv, "yuv422_yuy2")), gray)
    uyvy = np.zeros((6, 16), np.uint8)
    uyvy[:, 1::2] = gray                       # U Y V Y
    assert np.array_equal(image_to_gray(image_msg(uyvy, "yuv422")), gray)
    with pytest.raises(ValueError):
        image_to_gray(image_msg(gray, "32FC1"))


@pytest.fixture
def node():
    import rclpy

    from localizacion.visual_localizer import VisualLocalizerNode
    rclpy.init()
    n = VisualLocalizerNode()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def callbacks(node):
    return {s.topic_name: s.callback for s in node.subscriptions}


def test_pipeline_publishes_corrected_odometry(node):
    published = []
    node.odom_pub.publish = published.append
    subs = callbacks(node)
    info = CameraInfo()
    info.k = sim.K.ravel().tolist()
    info.d = sim.D.tolist()
    subs["/camera/camera_info"](info)

    room, t_base_cam = sim.Room(), camera_extrinsic(0.08, 0.0, 0.15)
    for step in range(10):
        pose = (-0.6 + 0.04 * step, 0.0, 0.0)
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose[0], pose[1]
        odom.pose.pose.orientation.w = 1.0
        subs["/odom"](odom)
        image = image_msg(room.render(camera_pose(pose, t_base_cam)), "mono8")
        image.header.stamp = stamp
        subs["/camera/image_raw"](image)
        node._process()

    assert len(node.localizer.keyframes) >= 2 and len(node.localizer.map_points) > 0
    assert published and published[-1].header.frame_id == "map"
    corrected = published[-1].pose.pose.position
    assert math.hypot(corrected.x - (-0.6 + 0.36), corrected.y) < 0.05
