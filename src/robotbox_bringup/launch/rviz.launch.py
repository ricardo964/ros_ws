"""RViz on the PC with the robot's view: TF (odom -> base_link orientation, sensor frames),
ultrasonic range, camera image and the ArUco debug image.

    ros2 launch robotbox_bringup rviz.launch.py
    ros2 launch robotbox_bringup rviz.launch.py rviz_config:=/path/to/other.rviz

The PC needs the robot's ROS_DOMAIN_ID and the same network.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory("robotbox_bringup"), "rviz", "robot.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value=default),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", LaunchConfiguration("rviz_config")]),
    ])
