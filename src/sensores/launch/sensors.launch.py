import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("sensores"), "config", "sensors.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        DeclareLaunchArgument("tachometers", default_value="false",
                              description="Start the tachometers node (off by default: "
                                          "the IR tachometers do not work)"),
        # wheel/left/angular_velocity, wheel/right/angular_velocity (std_msgs/Float64, rad/s)
        Node(package="sensores", executable="tachometers", name="tachometers",
             output="screen", parameters=[config],
             condition=IfCondition(LaunchConfiguration("tachometers"))),
        # ultrasonic/range (sensor_msgs/Range, meters)
        Node(package="sensores", executable="ultrasonic", name="ultrasonic",
             output="screen", parameters=[config]),
        # imu/raw_acc, imu/raw_gyro, imu/acc, imu/gyro, imu/orientation_euler (Vector3Stamped),
        # imu/orientation (QuaternionStamped), imu/data_raw (sensor_msgs/Imu)
        # and the static TF base_link -> imu_link
        Node(package="sensores", executable="imu", name="imu",
             output="screen", parameters=[config]),
    ])
