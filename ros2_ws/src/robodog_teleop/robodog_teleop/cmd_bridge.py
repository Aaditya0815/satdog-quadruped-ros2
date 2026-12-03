"""
robodog_cmd_bridge - ROS 2 node: turns ROS commands into the text commands of the
robodog_fwdback_serial_esp32 firmware and sends them to the ESP32. Two ways to reach it:
  DIRECT SERIAL (Linux, native ROS 2):  -p serial_port:=/dev/ttyUSB0
  TCP (Mac + Docker):  default; serial_tcp_bridge.py on the Mac forwards to the USB port
                       (Docker Desktop on macOS cannot open USB serial ports itself).
Works on ROS 2 Humble and Jazzy.

Subscribes
  /cmd_vel           geometry_msgs/Twist   linear.x > +deadband -> "f", < -deadband -> "b", else "s"
  /robodog/command   std_msgs/String       sent as-is: stand, f, b, s, limp, speed 1.2, show ...
Publishes
  /robodog/status    std_msgs/String       every line the ESP32 prints

Safety: if walking because of /cmd_vel and no /cmd_vel arrives for `timeout` seconds, sends "s".
(f/b sent on /robodog/command keep walking, like typing them in the Serial Monitor; the
firmware itself still auto-stops after 60 s.)
Only changes are sent (f/b/s are not repeated every message).

Safety stop: walking (f/b from any source) is only allowed while satdog_safety says /safety_stop
is false and has said so within safety_timeout (0.5 s). Otherwise f/b are dropped and the dog gets "s".
require_safety:=false turns this off (rollback, or running without satdog_safety).

Parameters: serial_port ("" = use TCP), baud (115200), host (host.docker.internal), port (5005),
            deadband (0.02 m/s), timeout (1.0 s), require_safety (true), safety_timeout (0.5 s),
            dry_run (false: true = log what would be sent, no ESP needed; for testing)
"""
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

WALK = ("f", "b", "forward", "back")


def safety_block(require, stop, last_time, now, timeout):
    """Why walking is blocked, or "" if allowed. last_time: when /safety_stop last arrived (None = never)."""
    if not require:
        return ""
    if last_time is None or now - last_time > timeout:
        return "no /safety_stop from satdog_safety"
    return "/safety_stop is on" if stop else ""


class CmdBridge(Node):
    def __init__(self):
        super().__init__("robodog_cmd_bridge")
        self.host = self.declare_parameter("host", "host.docker.internal").value
        self.port = int(self.declare_parameter("port", 5005).value)
        self.deadband = float(self.declare_parameter("deadband", 0.02).value)
        self.timeout = float(self.declare_parameter("timeout", 1.0).value)
        self.serial_port = str(self.declare_parameter("serial_port", "").value)
        self.baud = int(self.declare_parameter("baud", 115200).value)
        self.require_safety = bool(self.declare_parameter("require_safety", True).value)
        self.safety_timeout = float(self.declare_parameter("safety_timeout", 0.5).value)
        self.dry_run = bool(self.declare_parameter("dry_run", False).value)
        self.safety_stop, self.safety_time, self.block_reason = True, None, None
        self.sock = None          # socket (TCP mode) or serial.Serial (serial mode)
        self.lock = threading.Lock()
        self.state = "s"
        self.from_twist = False
        self.last_twist = 0.0
        self.last_connect_try = 0.0
        self.status_pub = self.create_publisher(String, "robodog/status", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_twist, 10)
        self.create_subscription(String, "robodog/command", self.on_command, 10)
        self.create_subscription(Bool, "/safety_stop", self.on_safety,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.tick)
        target = "DRY RUN" if self.dry_run else self.serial_port or f"{self.host}:{self.port}"
        self.get_logger().info(f"robodog_cmd_bridge -> {target}  (timeout {self.timeout}s, "
                               f"safety stop {'required' if self.require_safety else 'OFF'})")
        if not self.dry_run:
            self.connect()

    # ---------- TCP ----------
    def connect(self):
        self.last_connect_try = time.time()
        if self.serial_port:
            return self.connect_serial()
        try:
            s = socket.create_connection((self.host, self.port), timeout=2.0)
            s.settimeout(None)
            with self.lock:
                self.sock = s
            threading.Thread(target=self.reader, args=(s,), daemon=True).start()
            self.get_logger().info("connected to serial bridge")
            return True
        except OSError as e:
            self.get_logger().warn(f"cannot reach serial bridge at {self.host}:{self.port} ({e}); retrying")
            return False

    def connect_serial(self):
        try:
            import serial
        except ImportError:
            self.get_logger().error("pyserial missing: sudo apt install python3-serial")
            return False
        try:
            ser = serial.Serial(self.serial_port, self.baud, timeout=0.1)
        except Exception as e:
            self.get_logger().warn(f"cannot open {self.serial_port} ({e}); retrying. "
                                   "Permission denied? sudo usermod -aG dialout $USER, then log out/in")
            return False
        time.sleep(2.0)                       # opening the port resets most ESP32 boards
        with self.lock:
            self.sock = ser
        threading.Thread(target=self.serial_reader, args=(ser,), daemon=True).start()
        self.get_logger().info(f"opened {self.serial_port} @ {self.baud}")
        return True

    def serial_reader(self, ser):
        buf = b""
        try:
            while True:
                data = ser.read(256)
                if not data:
                    continue
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").rstrip("\r")
                    if text:
                        self.status_pub.publish(String(data=text))
                        self.get_logger().info(f"ESP32: {text}")
        except Exception:
            pass
        with self.lock:
            if self.sock is ser:
                self.sock = None
        self.get_logger().warn("serial port closed")

    def reader(self, s):
        buf = b""
        try:
            while True:
                data = s.recv(1024)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").rstrip("\r")
                    if text:
                        self.status_pub.publish(String(data=text))
                        self.get_logger().info(f"ESP32: {text}")
        except OSError:
            pass
        with self.lock:
            if self.sock is s:
                self.sock = None
        self.get_logger().warn("serial bridge disconnected")

    def send(self, line):
        if self.dry_run:
            self.get_logger().info(f"[dry run] -> {line}")
            return True
        with self.lock:
            s = self.sock
        if s is None and time.time() - self.last_connect_try > 2.0:
            self.connect()
            with self.lock:
                s = self.sock
        if s is None:
            self.get_logger().warn(f"not connected - dropped '{line}'")
            return False
        try:
            data = (line + "\n").encode()
            if self.serial_port:
                s.write(data)
            else:
                s.sendall(data)
            self.get_logger().info(f"-> {line}")
            return True
        except Exception:
            with self.lock:
                self.sock = None
            return False

    # ---------- ROS ----------
    def blocked(self):
        return safety_block(self.require_safety, self.safety_stop, self.safety_time,
                            time.monotonic(), self.safety_timeout)

    def on_safety(self, msg):
        self.safety_stop, self.safety_time = msg.data, time.monotonic()
        self.tick()

    def on_twist(self, msg):
        v = msg.linear.x
        want = "f" if v > self.deadband else "b" if v < -self.deadband else "s"
        if want != "s" and (why := self.blocked()):
            self.get_logger().warn(f"safety stop ({why}) - dropped /cmd_vel '{want}'", throttle_duration_sec=1.0)
            want = "s"
        self.last_twist = time.time()
        if want != self.state or not self.from_twist:
            if want != self.state and self.send(want):
                self.state = want
            self.from_twist = True

    def on_command(self, msg):
        line = msg.data.strip()
        if not line:
            return
        if line in WALK and (why := self.blocked()):
            self.get_logger().warn(f"safety stop ({why}) - dropped '{line}'")
            return
        if self.send(line):
            if line in ("f", "b", "s", "forward", "back", "stop"):
                self.state = line[0]
                self.from_twist = False
            if line in ("limp", "stand"):
                self.state = "s"

    def tick(self):
        why = self.blocked()
        if why != self.block_reason:   # log every transition
            log = self.get_logger()
            log.warn(f"safety: walking BLOCKED ({why})") if why else log.info("safety: walking allowed")
            self.block_reason = why
        if why and self.state in ("f", "b"):
            if self.send("s"):
                self.state = "s"
        with self.lock:
            connected = self.sock is not None
        if not self.dry_run and not connected and time.time() - self.last_connect_try > 2.0:
            self.connect()
        if self.from_twist and self.state in ("f", "b") and time.time() - self.last_twist > self.timeout:
            self.get_logger().warn("no /cmd_vel - stopping")
            if self.send("s"):
                self.state = "s"


def main():
    rclpy.init()
    node = CmdBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send("s")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
