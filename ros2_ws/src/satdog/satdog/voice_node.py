"""SatDog on ROS 2: voice, face recognition and the face UI, plus spoken movement commands.

Publishes
  /cmd_vel           geometry_msgs/Twist   spoken walking ("walk forward", "go back")
  /robodog/command   std_msgs/String       "stand" before the first walk, "s" on "stop", "stand" on "sit/stand"
  /satdog/command  std_msgs/String       name of the last spoken command (forward, stop, ...)
  /satdog/heard    std_msgs/String       everything the speech recogniser heard
  /satdog/people   std_msgs/String       JSON {"people": [...], "unknown": n} when it changes
  /satdog/obstacles  std_msgs/String     JSON nearest obstacle in metres: {"front", "left", "right", "back"}

Subscribes /scan (Lidar), only as a safety check: walking forward/backward stops by itself when
something is within stop_dist in that direction, and won't start if it already is. Nothing from the
Lidar goes to the voice app.
Parameters: obstacle_stop (false = Lidar never stops walking), front_angle_deg (Lidar mounting: which
scan angle is the robot's front), stop_dist,
ignore_below (closer hits are the robot's own body).

SatDog itself lives outside ROS (parameter voice_dir, default ~/satdog_voice) and runs unchanged;
this node only hooks into it. The UI has to own the main thread (pygame), so rclpy spins in a
background thread.
"""
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from satdog.obstacles import nearest
from satdog.voice_commands import SPEED, Command, parse


class VoiceNode(Node):
    def __init__(self):
        super().__init__("satdog_voice")
        self.voice_dir = Path(self.declare_parameter("voice_dir", str(Path.home() / "satdog_voice")).value).expanduser()
        self.cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.robodog = self.create_publisher(String, "/robodog/command", 10)
        self.standing = False        # the ESP32 ignores walking until it has been sent "stand"
        self.command = self.create_publisher(String, "/satdog/command", 10)
        self.heard = self.create_publisher(String, "/satdog/heard", 10)
        self.people = self.create_publisher(String, "/satdog/people", 10)
        self.motion = Twist()
        self.motion_until = 0.0      # 0 = no timed motion running
        self.create_timer(0.1, self._drive)   # keep /cmd_vel alive while walking (cmd_bridge stops after 1 s of silence)
        self.front_deg = float(self.declare_parameter("front_angle_deg", 0.0).value)
        self.stop_dist = float(self.declare_parameter("stop_dist", 0.35).value)
        # false: the Lidar never stops or blocks walking (it still publishes /satdog/obstacles)
        self.obstacle_stop = bool(self.declare_parameter("obstacle_stop", True).value)
        self.add_on_set_parameters_callback(self._on_params)   # ros2 param set ... obstacle_stop false
        # Lidar hits closer than this are the robot itself (body, mount, cables), not obstacles
        self.ignore_below = float(self.declare_parameter("ignore_below", 0.25).value)
        self.near = {}               # latest nearest-obstacle reading per direction (empty until the Lidar speaks)
        self.obstacles = self.create_publisher(String, "/satdog/obstacles", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)

    def on_heard(self, text):
        self.heard.publish(String(data=text))
        cmd = parse(text)
        if not cmd:
            return None              # normal conversation: SatDog asks the LLM
        self.get_logger().info(f"voice command: {cmd.name} ({text!r})")
        return self._do(cmd)

    def on_command(self, action, seconds):
        """Gemini Live's move_robot tool: action is forward, backward, stop or stand."""
        self.get_logger().info(f"move_robot: {action} {seconds:.0f}s")
        vx = {"forward": SPEED, "backward": -SPEED}.get(action, 0.0)
        name = {"stand": "sit"}.get(action, action)
        return self._do(Command(name, vx, 0.0, min(max(seconds, 1.0), 15.0) if vx else 0.0, f"Done: {action}."))

    def _blocked(self, vx):
        """Distance to something too close in the walking direction (vx > 0 forward), else None."""
        d = self.near.get("front" if vx > 0 else "back") if vx and self.obstacle_stop else None
        return d if d is not None and d < self.stop_dist else None

    def _do(self, cmd):
        self.command.publish(String(data=cmd.name))
        if (d := self._blocked(cmd.vx)) is not None:
            self.get_logger().warn(f"not walking {cmd.name}: obstacle {d:.2f} m away")
            return f"Can't go {cmd.name}: something is too close."
        if cmd.wz:
            return "I can't turn yet. I can walk forward or back."   # ponytail: firmware has no turning; drop this once it does
        if cmd.name == "stop":
            self.robodog.publish(String(data="s"))
        elif cmd.name == "sit" or not self.standing:
            self.robodog.publish(String(data="stand"))
            self.standing = True
        self.motion = Twist()
        self.motion.linear.x, self.motion.angular.z = cmd.vx, cmd.wz
        self.motion_until = time.time() + cmd.seconds if (cmd.vx or cmd.wz) else 0.0
        self.cmd_vel.publish(self.motion)
        return cmd.reply

    def on_scan(self, scan):
        self.near = nearest(scan.ranges, scan.angle_min, scan.angle_increment,
                            max(scan.range_min, self.ignore_below), scan.range_max, self.front_deg)
        self.obstacles.publish(String(data=json.dumps(self.near)))
        if self.motion_until and (d := self._blocked(self.motion.linear.x)) is not None:
            self.get_logger().warn(f"obstacle {d:.2f} m away while walking: stopping")
            self._do(Command("stop", 0.0, 0.0, 0.0, ""))

    def _on_params(self, params):
        for p in params:
            if p.name == "obstacle_stop":
                self.obstacle_stop = bool(p.value)
                self.get_logger().info(f"obstacle stop {'on' if self.obstacle_stop else 'off'}")
        return SetParametersResult(successful=True)

    def on_people(self, people, unknown):
        self.people.publish(String(data=json.dumps({"people": people, "unknown": unknown})))

    def _drive(self):
        if not self.motion_until:
            return
        if time.time() < self.motion_until:
            self.cmd_vel.publish(self.motion)
        else:
            self.motion_until = 0.0
            self.cmd_vel.publish(Twist())


def main():
    rclpy.init()
    node = VoiceNode()
    sys.path.insert(0, str(node.voice_dir))
    os.chdir(node.voice_dir)   # SatDog loads .env, voices/, face_reco/ relative to its folder
    from satdog_core import SatDogCore
    from satdog_ui import SatDogUI

    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    # under systemd, camera.py runs as its own unit (satdog-camera)
    camera = None if os.environ.get("SATDOG_CAMERA_EXTERNAL") else subprocess.Popen([sys.executable, "camera.py"])
    core = SatDogCore()
    # the local-model app calls on_heard with each transcript; the Gemini Live app calls on_command
    # from its move_robot tool
    core.on_heard, core.on_command, core.on_people = node.on_heard, node.on_command, node.on_people
    try:
        core.start()
        SatDogUI(core).run()
    finally:
        node.cmd_vel.publish(Twist())
        core.stop()
        if camera:
            camera.terminate()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
