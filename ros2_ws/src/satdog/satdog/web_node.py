"""SatDog web remote: a page at http://<orin>:8080 to drive the servos from a laptop or phone.

Uses only Python's built-in web server. The page polls /api/state and posts commands:
  POST /api/cmd   {"cmd": "stand"}      sent to the servo ESP as-is (/robodog/command)
  POST /api/walk  {"dir": 1 | -1 | 0}   hold-to-walk: the page repeats it every 0.2 s while a button
                                        is held; walking stops HOLD_TIMEOUT after the last one
  POST /api/safety {"on": true}         Lidar safety stop on/off (also switches satdog_voice's)
  GET  /api/state                       ESP replies, obstacle distances, scan points, safety, walking,
                                        Orin CPU / memory / uptime

The Lidar safety stop works like satdog_voice's: walking forward/backward stops, or won't start,
when something is within stop_dist in that direction.
"""
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Log, Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from satdog.obstacles import nearest

PAGE = Path(__file__).with_name("web_index.html")
SCAN_POINTS = 360    # scan points sent to the page (downsampled)
HOLD_TIMEOUT = 0.6   # seconds without a walk refresh from the page before walking stops
SPEED = 0.3          # m/s on /cmd_vel; only the sign matters to the ESP bridge


class WebNode(Node):
    def __init__(self):
        super().__init__("satdog_web")
        self.port = int(self.declare_parameter("port", 8080).value)
        self.front_deg = float(self.declare_parameter("front_angle_deg", 0.0).value)
        self.ignore_below = float(self.declare_parameter("ignore_below", 0.25).value)
        self.stop_dist = float(self.declare_parameter("stop_dist", 0.35).value)
        self.safety = bool(self.declare_parameter("obstacle_stop", True).value)
        self.robodog = self.create_publisher(String, "/robodog/command", 10)
        self.cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.param_clients = [self.create_client(SetParameters, f"/{n}/set_parameters")
                              for n in ("satdog_voice", "satdog_safety")]
        self.esp = deque(maxlen=200)       # (seq, time, line) of everything the ESP printed
        self.seq = 0
        self.esp_seen = None               # last time the ESP itself printed something
        self.near, self.scan_time, self.scan_hz, self.points = {}, 0.0, 0.0, []
        self.cpu_prev = self._cpu_times()
        self.walk_dir, self.walk_until, self.blocked = 0, 0.0, ""
        self.lock = threading.Lock()
        self.create_subscription(String, "/robodog/status", self.on_status, 50)
        # the servo bridge's own log (sent / dropped / can't open the port), so the page is useful without the ESP
        self.bridge_ok, self.bridge_seen = None, {}   # bridge_seen: message -> last time shown
        self.create_subscription(Log, "/rosout", self.on_rosout, 50)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.drive)

    # ---- ROS side ----
    def on_status(self, msg):
        self.esp_seen = time.time()
        with self.lock:
            self.seq += 1
            self.esp.append((self.seq, time.time(), msg.data))

    def on_rosout(self, log):
        if log.name != "robodog_cmd_bridge" or log.msg.startswith("ESP32:"):
            return
        text = log.msg
        if text.startswith("opened"):
            self.bridge_ok = True
        elif text.startswith(("not connected", "cannot open", "serial port closed")):
            self.bridge_ok = False
            text = text.split(" (")[0].split(";")[0]     # short form: "cannot open /dev/ttyUSB1"
        # the bridge repeats itself: while a walk button is held, and every 2 s while it can't find the ESP
        window = 30 if text.startswith("cannot open") else 2
        if time.time() - self.bridge_seen.get(text, 0) < window:
            return
        self.bridge_seen[text] = time.time()
        with self.lock:
            self.seq += 1
            self.esp.append((self.seq, time.time(), "[bridge] " + text))

    def on_scan(self, scan):
        self.near = nearest(scan.ranges, scan.angle_min, scan.angle_increment,
                            max(scan.range_min, self.ignore_below), scan.range_max, self.front_deg)
        now = time.time()
        if self.scan_time:
            self.scan_hz = 0.8 * self.scan_hz + 0.2 / max(now - self.scan_time, 1e-3)
        self.scan_time = now
        # [x, y] in metres, robot frame (x forward, y left), for the page's scan view
        step = max(1, len(scan.ranges) // SCAN_POINTS)
        pts = []
        for i in range(0, len(scan.ranges), step):
            r = scan.ranges[i]
            if scan.range_min < r < scan.range_max and math.isfinite(r):
                a = scan.angle_min + i * scan.angle_increment - math.radians(self.front_deg)
                pts.append([round(r * math.cos(a), 3), round(r * math.sin(a), 3)])
        self.points = pts

    @staticmethod
    def _cpu_times():
        with open("/proc/stat") as f:
            v = [int(x) for x in f.readline().split()[1:]]
        return sum(v), v[3] + v[4]          # total, idle (idle + iowait)

    def system(self):
        total, idle = self._cpu_times()
        dt, di = total - self.cpu_prev[0], idle - self.cpu_prev[1]
        self.cpu_prev = (total, idle)
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":")
                mem[k] = int(v.split()[0]) * 1024
        with open("/proc/uptime") as f:
            up = float(f.read().split()[0])
        return {"cpu": 100 * (1 - di / dt) if dt else 0, "mem_used": mem["MemTotal"] - mem["MemAvailable"],
                "mem_total": mem["MemTotal"], "uptime": up, "load": os.getloadavg()[0]}

    def too_close(self, direction):
        """Distance to an obstacle within stop_dist in the walking direction, else None."""
        if not (self.safety and direction):
            return None
        d = self.near.get("front" if direction > 0 else "back")
        return d if d is not None and d < self.stop_dist else None

    def send(self, cmd):
        self.robodog.publish(String(data=cmd))
        self.get_logger().info(f"web -> {cmd}")

    def walk(self, direction):
        if direction and (d := self.too_close(direction)) is not None:
            self.blocked = f"Blocked: something {d:.2f} m {'ahead' if direction > 0 else 'behind'}"
            direction = 0
        elif direction:
            self.blocked = ""
        if direction and not self.walk_dir:
            self.send("stand")             # harmless if already standing; walking needs it first
        self.walk_dir = direction
        self.walk_until = time.time() + HOLD_TIMEOUT if direction else 0.0
        if not direction:
            self.cmd_vel.publish(Twist())

    def drive(self):
        """Keep /cmd_vel alive while a walk button is held; stop on timeout or obstacle."""
        if not self.walk_dir:
            return
        d = self.too_close(self.walk_dir)
        if d is not None:
            self.blocked = f"Stopped: obstacle {d:.2f} m away"
        if d is not None or time.time() > self.walk_until:
            self.walk(0)
            return
        t = Twist()
        t.linear.x = SPEED * self.walk_dir
        self.cmd_vel.publish(t)

    def set_safety(self, on):
        self.safety = on
        v = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on)
        for c in self.param_clients:   # keep satdog_voice's and satdog_safety's safety stop in step
            if c.service_is_ready():
                c.call_async(SetParameters.Request(parameters=[Parameter(name="obstacle_stop", value=v)]))

    def state(self, since):
        with self.lock:
            lines = [{"seq": s, "t": t, "line": l} for s, t, l in self.esp if s > since]
        return {"esp": lines, "obstacles": self.near, "lidar_age": time.time() - self.scan_time if self.scan_time else None,
                "points": self.points, "bridge_ok": self.bridge_ok, "scan_hz": self.scan_hz, "system": self.system(), "stop_dist": self.stop_dist,
                "safety": self.safety, "walking": self.walk_dir, "blocked": self.blocked,
                "esp_seen": self.esp_seen, "now": time.time()}


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):   # quiet: the page polls several times a second
            pass

        def reply(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif self.path.startswith("/api/state"):
                since = int(self.path.partition("since=")[2] or 0)
                self.reply(200, node.state(since))
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            except ValueError:
                return self.reply(400, {"error": "bad JSON"})
            if self.path == "/api/cmd" and str(body.get("cmd", "")).strip():
                node.send(str(body["cmd"]).strip()[:64])
            elif self.path == "/api/walk":
                node.walk(max(-1, min(1, int(body.get("dir", 0)))))
            elif self.path == "/api/safety":
                node.set_safety(bool(body.get("on", True)))
            else:
                return self.reply(400, {"error": "unknown request"})
            self.reply(200, {"ok": True, "blocked": node.blocked})

    return Handler


def main():
    rclpy.init()
    node = WebNode()
    server = ThreadingHTTPServer(("0.0.0.0", node.port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"SatDog web remote on http://0.0.0.0:{node.port}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel.publish(Twist())
        server.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
