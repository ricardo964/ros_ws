"""Launch the visual localizer with its parameters YAML."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("localizacion"), "config", "localization.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        # subscribes camera/image_raw, camera/camera_info, odom
        # publishes TF map -> odom, localization/odometry, localization/camera_pose,
        # localization/map_points, localization/status
        Node(package="localizacion", executable="visual_localizer", name="visual_localizer",
             output="screen", parameters=[config]),
    ])
