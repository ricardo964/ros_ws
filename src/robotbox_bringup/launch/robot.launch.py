"""The whole robot in one launch: camera, sensors, motors and the autonomy nodes.

    ros2 launch robotbox_bringup robot.launch.py
    ros2 launch robotbox_bringup robot.launch.py camera:=false   # camera started elsewhere

In Docker each part runs in its own service instead (camera, sensors, motor, autonomy).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, name, arguments=None):
    path = os.path.join(get_package_share_directory(package), "launch", name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=(arguments or {}).items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true",
                              description="start usb_cam (needs the usb_cam package)"),
        DeclareLaunchArgument("camera_config_dir", default_value="/config",
                              description="folder with usb_cam.yaml and webcam_calibration.yaml"),
        DeclareLaunchArgument("mission_file", default_value=""),
        DeclareLaunchArgument("debug_image", default_value="false"),

        Node(package="usb_cam", executable="usb_cam_node_exe", name="camera",
             namespace="camera", output="screen", condition=IfCondition(
                 LaunchConfiguration("camera")),
             parameters=[
                 [LaunchConfiguration("camera_config_dir"), "/usb_cam.yaml"],
                 {"camera_info_url": ["file://", LaunchConfiguration("camera_config_dir"),
                                      "/webcam_calibration.yaml"]}]),
        include("sensores", "sensors.launch.py"),
        include("motor", "motor.launch.py"),
        include("robotbox_bringup", "autonomy.launch.py", {
            "mission_file": LaunchConfiguration("mission_file"),
            "debug_image": LaunchConfiguration("debug_image")}),
    ])
