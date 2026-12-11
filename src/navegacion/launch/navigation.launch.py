"""Launch the grid navigator (navigation layer) with its parameters YAML.

localization:=true navigates with the drift-corrected pose of the visual localizer: the robot
pose comes from localization/odometry instead of odom, the grid, goals and plan are in the
map frame (frame published by the localizer as map -> odom), and the localizer's triangulated
points (localization/map_points, map frame) are used as obstacles too. Without the localization
node running there is no pose: the navigator warns and ignores goals.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def navigator(context):
    use_localization = LaunchConfiguration("localization").perform(context).lower() == "true"
    parameters = [LaunchConfiguration("config")]
    remappings = []
    if use_localization:
        parameters.append({"odom_frame": "map", "camera_obstacles": True})
        remappings.append(("odom", "localization/odometry"))
    # subscribes target, goal_pose, navigation/cancel, navigation/explore, odom,
    #   ultrasonic/range, imu/acc (and localization/map_points)
    # publishes cmd_vel, map, costmap, plan, navigation/status; action navigate_to
    return [Node(package="navegacion", executable="navigator", name="navigator",
                 output="screen", parameters=parameters, remappings=remappings)]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("navegacion"), "config", "navigation.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        DeclareLaunchArgument("localization", default_value="false",
                              description="use the visual localizer's corrected pose (map frame)"),
        OpaqueFunction(function=navigator),
    ])
