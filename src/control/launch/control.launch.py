"""Launch the base controller (control layer) with its parameters YAML."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("control"), "config", "control.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        # subscribes cmd_vel, wheel/*/angular_velocity, imu/gyro
        # publishes motor/pwm_*, motor/en_*, odom and the TF odom -> base_link
        Node(package="control", executable="base_controller", name="base_controller",
             output="screen", parameters=[config]),
    ])
