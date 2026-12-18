"""Static TF of the sensors that have no node publishing one (RViz needs them):

    base_link -> ultrasonic_link            HC-SR04, looking along +x
    base_link -> camera_link -> camera_optical_link   C270 (optical: z forward, x right, y down)

base_link -> imu_link comes from the imu node, odom -> base_link (rotation only) too.
The positions are ASSUMPTIONS: measure them on the robot and pass them as launch arguments.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_tf(name, parent, child, xyz, rpy=("0", "0", "0")):
    args = []
    for flag, value in zip(("--x", "--y", "--z", "--roll", "--pitch", "--yaw"), (*xyz, *rpy),
                           strict=True):
        args += [flag, value]
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name,
                arguments=args + ["--frame-id", parent, "--child-frame-id", child])


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("ultrasonic_x", default_value="0.10",
                              description="HC-SR04 front face, m ahead of base_link"),
        DeclareLaunchArgument("ultrasonic_z", default_value="0.05"),
        DeclareLaunchArgument("camera_x", default_value="0.08",
                              description="C270 lens, m ahead of base_link"),
        DeclareLaunchArgument("camera_z", default_value="0.12"),

        static_tf("ultrasonic_tf", "base_link", "ultrasonic_link",
                  (arg("ultrasonic_x"), "0", arg("ultrasonic_z"))),
        static_tf("camera_tf", "base_link", "camera_link",
                  (arg("camera_x"), "0", arg("camera_z"))),
        # REP 103: optical frame = camera_link rotated roll -90°, yaw -90°
        static_tf("camera_optical_tf", "camera_link", "camera_optical_link",
                  ("0", "0", "0"), ("-1.5707963267948966", "0", "-1.5707963267948966")),
    ])
