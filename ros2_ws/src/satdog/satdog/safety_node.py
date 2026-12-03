"""satdog_safety: the Lidar safety stop on its own, independent of the voice and web nodes.

Publishes /safety_stop (std_msgs/Bool, latched) 10 times a second:
  true  when something is within stop_dist in the front sector, or the latest /scan is older
        than max_age (Lidar dead or never started = stop)
  false only when the front is clear AND the data is fresh
robodog_cmd_bridge drops f/b while it is true, or when it stops hearing from this node.

Parameters: stop_dist (0.35 m), max_age (0.3 s), front_angle_deg, ignore_below (0.25 m),
obstacle_stop (true; false = always publish false, the Lidar never stops walking; settable at runtime).
"""
import time

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from satdog.obstacles import nearest, stop_reason

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SafetyNode(Node):
    def __init__(self):
        super().__init__("satdog_safety")
        self.stop_dist = float(self.declare_parameter("stop_dist", 0.35).value)
        self.max_age = float(self.declare_parameter("max_age", 0.3).value)
        self.front_deg = float(self.declare_parameter("front_angle_deg", 0.0).value)
        self.ignore_below = float(self.declare_parameter("ignore_below", 0.25).value)
        self.enabled = bool(self.declare_parameter("obstacle_stop", True).value)
        self.add_on_set_parameters_callback(self.on_params)
        self.front, self.scan_time, self.reason = None, None, None
        self.pub = self.create_publisher(Bool, "/safety_stop", LATCHED)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.check)
        self.check()

    def on_scan(self, scan):
        self.front = nearest(scan.ranges, scan.angle_min, scan.angle_increment,
                             max(scan.range_min, self.ignore_below), scan.range_max, self.front_deg)["front"]
        self.scan_time = time.monotonic()
        self.check()

    def check(self):
        age = None if self.scan_time is None else time.monotonic() - self.scan_time
        reason = stop_reason(self.front, age, self.stop_dist, self.max_age) if self.enabled else ""
        if reason.split(":")[0] != (self.reason or "?").split(":")[0]:   # log when the kind changes, not every tick
            log = self.get_logger()
            log.warn(f"STOP: {reason}") if reason else log.info("clear" if self.enabled else "clear (obstacle_stop off)")
            self.reason = reason
        self.pub.publish(Bool(data=bool(reason)))

    def on_params(self, params):
        for p in params:
            if p.name == "obstacle_stop":
                self.enabled = bool(p.value)
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
