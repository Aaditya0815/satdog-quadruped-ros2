"""Safety-stop logic, no robot needed: python3 test/test_safety.py (on the Orin, ROS sourced)."""
from satdog.obstacles import stop_reason
from robodog_teleop.cmd_bridge import safety_block

# satdog_safety: zone + stale data
assert stop_reason(None, None, 0.35, 0.3) != ""          # never had a scan: stop
assert stop_reason(None, 0.05, 0.35, 0.3) == ""          # fresh and clear: go
assert stop_reason(0.2, 0.05, 0.35, 0.3) != ""           # obstacle in the zone
assert stop_reason(1.0, 0.31, 0.35, 0.3) != ""           # stale data, even if clear

# cmd_bridge gate: safety_block(require, stop, last_time, now, timeout)
assert safety_block(True, False, 10.0, 10.2, 0.5) == ""          # fresh "clear": walk
assert safety_block(True, True, 10.0, 10.2, 0.5) != ""           # stop on
assert safety_block(True, False, None, 10.0, 0.5) != ""          # never heard satdog_safety
assert safety_block(True, False, 10.0, 10.6, 0.5) != ""          # satdog_safety went quiet
assert safety_block(False, True, None, 10.0, 0.5) == ""          # require_safety:=false
print("safety ok")
