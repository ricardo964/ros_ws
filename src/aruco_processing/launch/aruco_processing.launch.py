import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("aruco_processing"), "config", "aruco.yaml")
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        Node(package="aruco_processing", executable="aruco_processing_node",
             name="aruco_processing_node", output="screen", parameters=[config]),
    ])
