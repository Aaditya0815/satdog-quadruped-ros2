"""ros2 launch satdog satdog.launch.py [servo_port:=...] [lidar_port:=...] [voice:=true] [servos:=true] [lidar:=true] [rviz:=false] [web:=true]

Starts the whole robot:
  - SatDog (voice, face recognition, face UI on the screen); spoken walking commands -> /cmd_vel
  - robodog_cmd_bridge: /cmd_vel and /robodog/command -> servo ESP32 (it runs the gait itself)
  - RPLidar driver -> /scan, plus the base_link -> laser transform
SatDog runs with its own venv Python (~/satdog_voice/.venv) because its speech models aren't apt packages.
Ports are found automatically (satdog/ports.py); servo_port:= / lidar_port:= override them.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from satdog.ports import detect

VOICE = Path.home() / "satdog_voice"


def generate_launch_description():
    # Ask every USB serial port what it is, so it doesn't matter where things are plugged in.
    found = detect()
    print(f"[satdog] Lidar: {found['lidar'] or 'not found'} @ {found['lidar_baud']} | servo ESP: {found['servo'] or 'not found'}")
    lidar_tty = os.path.realpath(found["lidar"] or "")
    # ESP not found (unplugged, or powered off): wait on the first ttyUSB the Lidar isn't using; the bridge retries
    servo = found["servo"] or next(t for t in (f"/dev/ttyUSB{i}" for i in range(4)) if t != lidar_tty)
    robodog_cfg = os.path.join(get_package_share_directory("robodog_teleop"), "config", "robodog.yaml")
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("servo_port", default_value=servo),
        DeclareLaunchArgument("lidar_port", default_value=found["lidar"] or "none"),
        DeclareLaunchArgument("voice", default_value="true"),
        DeclareLaunchArgument("lidar", default_value=str(bool(found["lidar"])).lower()),   # its driver crashes without it
        DeclareLaunchArgument("servos", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),   # rviz2 window with the Lidar view
        # which Lidar angle (degrees, counter-clockwise) is the robot's front; check with /satdog/obstacles
        DeclareLaunchArgument("front_angle_deg", default_value="0.0"),
        DeclareLaunchArgument("ignore_below", default_value="0.25"),   # metres; closer = the robot itself
        DeclareLaunchArgument("obstacle_stop", default_value="true"),  # false: Lidar never stops walking
        DeclareLaunchArgument("web", default_value="true"),            # web remote on http://<orin>:8080
        # bridge refuses to walk without a fresh /safety_stop=false from satdog_safety; false = rollback
        DeclareLaunchArgument("require_safety", default_value="true"),
        DeclareLaunchArgument("dry_run", default_value="false"),       # bridge logs commands, no ESP
        Node(package="satdog", executable="safety", name="satdog_safety", output="screen",
             condition=IfCondition(arg("servos")),
             parameters=[{"front_angle_deg": arg("front_angle_deg"), "ignore_below": arg("ignore_below"),
                          "obstacle_stop": arg("obstacle_stop")}]),
        Node(package="robodog_teleop", executable="cmd_bridge", name="robodog_cmd_bridge", output="screen",
             condition=IfCondition(arg("servos")),
             parameters=[robodog_cfg, {"serial_port": arg("servo_port"), "require_safety": arg("require_safety"),
                                       "dry_run": arg("dry_run")}]),
        Node(package="rplidar_ros", executable="rplidar_composition", name="rplidar", output="screen",
             condition=IfCondition(arg("lidar")),
             parameters=[{"serial_port": arg("lidar_port"), "serial_baudrate": found["lidar_baud"] or 256000, "frame_id": "laser",
                          "angle_compensate": True}]),
        # ponytail: Lidar mounted at the body centre, 10 cm up; measure the real offset before SLAM
        Node(package="tf2_ros", executable="static_transform_publisher", condition=IfCondition(arg("lidar")),
             arguments=["--x", "0", "--y", "0", "--z", "0.10", "--frame-id", "base_link", "--child-frame-id", "laser"]),
        Node(package="satdog", executable="web", name="satdog_web", output="screen", condition=IfCondition(arg("web")),
             parameters=[{"front_angle_deg": arg("front_angle_deg"), "ignore_below": arg("ignore_below"),
                          "obstacle_stop": arg("obstacle_stop")}]),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log", condition=IfCondition(arg("rviz")),
             arguments=["-d", os.path.join(get_package_share_directory("satdog"), "rviz", "satdog.rviz")]),
        ExecuteProcess(cmd=[str(VOICE / ".venv/bin/python"), "-m", "satdog.voice_node",
                            "--ros-args", "-p", ["front_angle_deg:=", arg("front_angle_deg")],
                            "-p", ["ignore_below:=", arg("ignore_below")],
                            "-p", ["obstacle_stop:=", arg("obstacle_stop")]],
                       output="screen", condition=IfCondition(arg("voice"))),
    ])
