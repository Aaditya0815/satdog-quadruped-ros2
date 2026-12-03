"""Nearest obstacle per direction from a 2D Lidar scan. Pure Python, no ROS, so it is easy to test.

Angles follow ROS: 0 = the Lidar's forward, counter-clockwise positive (left). front_deg rotates
that if the Lidar is mounted turned on the robot.
"""
import math

SECTORS = {"front": (-30, 30), "left": (30, 150), "right": (-150, -30)}   # anything else is "back"


def nearest(ranges, angle_min, angle_inc, range_min, range_max, front_deg=0.0):
    """{"front": metres or None, "left": ..., "right": ..., "back": ...} for one scan."""
    best = dict.fromkeys(("front", "left", "right", "back"))
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max) or math.isinf(r) or math.isnan(r):
            continue
        a = (math.degrees(angle_min + i * angle_inc) - front_deg + 180) % 360 - 180
        side = next((name for name, (lo, hi) in SECTORS.items() if lo <= a < hi), "back")
        if best[side] is None or r < best[side]:
            best[side] = r
    return best


def stop_reason(front, scan_age, stop_dist, max_age):
    """Why walking must stop ("<kind>: <detail>"), or "" if it may go. front: nearest metres ahead (None = clear);
    scan_age: seconds since the last scan (None = never got one). Missing or old data = stop."""
    if scan_age is None:
        return "no Lidar data yet"
    if scan_age > max_age:
        return f"stale: Lidar data {scan_age * 1000:.0f} ms old"
    if front is not None and front < stop_dist:
        return f"obstacle: {front:.2f} m ahead"
    return ""


if __name__ == "__main__":
    assert stop_reason(None, None, 0.35, 0.3) == "no Lidar data yet"
    assert stop_reason(None, 0.1, 0.35, 0.3) == ""
    assert stop_reason(2.0, 0.1, 0.35, 0.3) == ""
    assert stop_reason(0.34, 0.1, 0.35, 0.3).startswith("obstacle:")
    assert stop_reason(0.35, 0.1, 0.35, 0.3) == ""                      # exactly at the limit: allowed
    assert stop_reason(None, 0.31, 0.35, 0.3).startswith("stale:")   # stale beats clear
    assert stop_reason(0.1, 0.5, 0.35, 0.3).startswith("stale:")
    inc = math.radians(1)
    scan = [float("inf")] * 360          # angle_min = -180 deg, one reading per degree
    scan[180] = 0.5                      # 0 deg: straight ahead
    scan[180 + 90] = 1.2                 # +90 deg: left
    scan[180 - 90] = 2.0                 # -90 deg: right
    n = nearest(scan, math.radians(-180), inc, 0.15, 12.0)
    assert n == {"front": 0.5, "left": 1.2, "right": 2.0, "back": None}, n
    # mounted turned 90 deg left: what the Lidar calls "left" is the robot's front
    assert nearest(scan, math.radians(-180), inc, 0.15, 12.0, front_deg=90)["front"] == 1.2
    scan[0] = 0.05                       # below range_min: ignored
    assert nearest(scan, math.radians(-180), inc, 0.15, 12.0)["back"] is None
    print("obstacles ok")
