"""navigation_node + aruco_processing_node + mission_node, and the sensors' static TF
(frames.launch.py).

Needs the drivers running (sensores, motor and the camera): see robot.launch.py or the
docker compose services camera, sensors and motor.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def config(package, name):
    return os.path.join(get_package_share_directory(package), "config", name)


def generate_launch_description():
    safety = LaunchConfiguration("safety_config")
    debug_image = LaunchConfiguration("debug_image")
    return LaunchDescription([
        DeclareLaunchArgument("safety_config",
                              default_value=config("robotbox_bringup", "safety.yaml")),
        DeclareLaunchArgument("navigation_config",
                              default_value=config("navigation", "navigation.yaml")),
        DeclareLaunchArgument("aruco_config",
                              default_value=config("aruco_processing", "aruco.yaml")),
        DeclareLaunchArgument("mission_config", default_value=config("mission", "mission.yaml")),
        DeclareLaunchArgument("mission_file", default_value="",
                              description=".aru file loaded at startup (it still needs 'start')"),
        DeclareLaunchArgument("debug_image", default_value="false"),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("robotbox_bringup"), "launch", "frames.launch.py"))),

        Node(package="navigation", executable="navigation_node", name="navigation_node",
             output="screen",
             parameters=[LaunchConfiguration("navigation_config"), safety],
             remappings=[("ultrasonic/front", "ultrasonic/range")]),
        Node(package="aruco_processing", executable="aruco_processing_node",
             name="aruco_processing_node", output="screen",
             parameters=[LaunchConfiguration("aruco_config"), {"debug_image": debug_image}]),
        Node(package="mission", executable="mission_node", name="mission_node", output="screen",
             parameters=[LaunchConfiguration("mission_config"), safety,
                         {"mission_file": LaunchConfiguration("mission_file")}]),
    ])
