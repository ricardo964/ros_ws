import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("navigation"), "config", "navigation.yaml")
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        Node(package="navigation", executable="navigation_node", name="navigation_node",
             output="screen", parameters=[config],
             # the sensores ultrasonic node publishes ultrasonic/range
             remappings=[("ultrasonic/front", "ultrasonic/range")]),
    ])
