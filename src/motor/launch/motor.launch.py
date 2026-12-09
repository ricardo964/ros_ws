import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("motor"), "config", "motor.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="Parameters YAML"),
        # subscribes motor/pwm_left, motor/pwm_right (std_msgs/Float64, -100..100 %)
        # and motor/en_left, motor/en_right (std_msgs/Bool)
        Node(package="motor", executable="motor_driver", name="motor_driver",
             output="screen", parameters=[config]),
    ])
