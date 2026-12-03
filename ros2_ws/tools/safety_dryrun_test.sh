#!/usr/bin/env bash
# Safety-stop integration test WITHOUT moving anything: the bridge runs with dry_run:=true (no ESP is
# opened, it only logs what it would send). Stop SatDog first (satdog stop). Run on the Orin:
#   tools/safety_dryrun_test.sh
# (a) obstacle blocks f   (b) Lidar killed -> "s" within 300 ms   (c) satdog_safety killed -> "s" within 500 ms
source /opt/ros/humble/setup.bash; source ~/satdog_ws/install/setup.bash
eval "$(cd ~/satdog_ws/src/satdog && python3 -m satdog.ports --env)"
[ -n "$LIDAR_PORT" ] || { echo "No Lidar found"; exit 1; }
D=$(mktemp -d); export RCUTILS_CONSOLE_OUTPUT_FORMAT="{time} [{name}] {message}"
now() { date +%s.%N; }
lidar()  { ros2 run rplidar_ros rplidar_composition --ros-args -r __node:=rplidar -p serial_port:=$LIDAR_PORT \
             -p serial_baudrate:=$LIDAR_BAUD -p frame_id:=laser -p angle_compensate:=true >> $D/lidar.log 2>&1 & LIDAR=$!; }
safety() { ros2 run satdog safety --ros-args -r __node:=satdog_safety "$@" >> $D/safety.log 2>&1 & SAFETY=$!; }
send()   { ros2 topic pub --once /robodog/command std_msgs/String "{data: $1}" >/dev/null 2>&1; }
# first bridge "[dry run] -> s" (or BLOCKED) after time $1, as "ms after"
first_after() { awk -v t0="$1" -v pat="$2" '$0 ~ pat && $1+0 > t0+0 {printf "%.0f ms", ($1 - t0) * 1000; exit}' $D/bridge.log; }
cleanup() { kill $LIDAR $SAFETY $BRIDGE 2>/dev/null; pkill -f "rplidar_composition|satdog/lib/satdog/safety|cmd_bridge.*dry_run" 2>/dev/null; }
trap cleanup EXIT

ros2 run robodog_teleop cmd_bridge --ros-args -r __node:=robodog_cmd_bridge -p dry_run:=true >> $D/bridge.log 2>&1 & BRIDGE=$!
# (0)-(c) test the heartbeat and stale-data paths, so a 1 cm stop zone keeps the desk/room out of it;
# (a) tests the zone itself
lidar; safety -p stop_dist:=0.01; sleep 12
grep -q "walking allowed" $D/bridge.log || { echo "Front not clear (or no scan): $(tail -1 $D/safety.log)"; echo "Clear the area in front of the Lidar and retry"; exit 1; }

echo "(0) clear, fresh data: f is passed on"
send f; sleep 1; grep -q "\[dry run\] -> f" $D/bridge.log && echo "    PASS" || echo "    FAIL"

echo "(b) kill the Lidar driver while walking"
T=$(now); kill -9 $LIDAR; pkill -9 -f rplidar_composition; sleep 1.5
echo "    satdog_safety: $(grep -o "STOP: .*" $D/safety.log | tail -1)"
echo "    bridge sent s after $(first_after $T '\\[dry run\\] -> s')  (limit 300 ms + one 50 ms tick)"

echo "(c) restart the Lidar, walk, kill satdog_safety"
lidar; sleep 10; send f; sleep 1
T=$(now); kill -9 $SAFETY; pkill -9 -f satdog/lib/satdog/safety; sleep 1.5
echo "    bridge blocked after $(first_after $T 'BLOCKED'), sent s after $(first_after $T '\\[dry run\\] -> s')  (limit 500 ms)"

echo "(a) obstacle in the zone (satdog_safety with stop_dist 50 m: everything counts as an obstacle)"
safety -p stop_dist:=50.0; sleep 3
send f; sleep 1
grep -q "dropped 'f'" $D/bridge.log && echo "    PASS: $(grep "dropped 'f'" $D/bridge.log | tail -1 | cut -d' ' -f2-)" || echo "    FAIL"
echo "Logs: $D"
