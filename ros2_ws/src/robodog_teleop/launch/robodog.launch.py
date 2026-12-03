"""ros2 launch robodog_teleop robodog.launch.py [serial_port:=/dev/ttyUSB0]"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("robodog_teleop"), "config", "robodog.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        Node(
            package="robodog_teleop",
            executable="cmd_bridge",
            name="robodog_cmd_bridge",
            output="screen",
            parameters=[cfg, {"serial_port": LaunchConfiguration("serial_port")}],
        ),
    ])
