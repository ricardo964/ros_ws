"""Launch the grid navigator (navigation layer) with its parameters YAML."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("navegacion"), "config", "navigation.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        # subscribes target, goal_pose, navigation/cancel, odom, ultrasonic/range
        # publishes cmd_vel, map, costmap, plan, navigation/status
        Node(package="navegacion", executable="navigator", name="navigator",
             output="screen", parameters=[config]),
    ])
