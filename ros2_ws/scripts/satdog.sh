#!/usr/bin/env bash
# satdog: one command to run and test the robot from a terminal on the Orin.
#   satdog help            this list
set -o pipefail
WS=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
LOG=/tmp/satdog.log

ros() { source /opt/ros/humble/setup.bash && source "$WS/install/setup.bash"; }
running() { pgrep -f "ros2 launch satdog" >/dev/null; }
esp_lines() { grep -aE "robodog_cmd_bridge\]: ESP32:" "$LOG" 2>/dev/null | sed "s/.*ESP32: //"; }

# send one text command to the servo ESP and print what it answers
send() {
  running || { echo "SatDog isn't running: satdog start" >&2; return 1; }
  local before; before=$(esp_lines | wc -l)
  ros2 topic pub --once /robodog/command std_msgs/String "{data: '$*'}" >/dev/null
  sleep 0.8
  esp_lines | tail -n +"$((before + 1))" | sed "s/^/  ESP: /"
  esp_lines | tail -n +"$((before + 1))" | grep -q "rst:0x" && echo "  !! the ESP rebooted: servos are limp again"
  return 0
}

ask() { read -rp "$1 " REPLY; }

# systemd units installed (systemd/install.sh): start/stop/restart go through them; launch args don't apply
# (settings live in ~/satdog_ws/satdog.env). `satdog start --launch ...` still uses ros2 launch.
if [ -f /etc/systemd/system/satdog.target ] && [ "$2" != --launch ]; then
  case "$1" in
    start|restart) sudo systemctl "$1" satdog.target; sleep 3; systemctl list-units 'satdog-*' --no-legend | awk '{print "  "$1, $3, $4}'; exit ;;
    stop)          sudo systemctl stop satdog.target 'satdog-*.service'; echo "Stopped"; exit ;;
  esac
fi
[ "$2" = --launch ] && set -- "$1" "${@:3}"

case "${1:-help}" in
  start)    # satdog start [launch args], e.g. satdog start voice:=false obstacle_stop:=false
    shift
    running && { echo "Already running (satdog restart to restart)"; exit 0; }
    (nohup "$WS/run_satdog.sh" "$@" > "$LOG" 2>&1 < /dev/null &)
    echo -n "Starting"
    for _ in $(seq 60); do grep -qE "core: ready|Traceback|robodog_cmd_bridge\]: opened" "$LOG" 2>/dev/null && break; echo -n .; sleep 1; done
    echo; grep -aE "\[satdog\]|Voice:" "$LOG" | sed "s/^/  /"
    ;;
  stop)     "$WS/stop_satdog.sh" ;;
  restart)  shift; "$WS/stop_satdog.sh" >/dev/null; "$0" start "$@" ;;
  status)
    ros
    running && echo "SatDog: running" || { echo "SatDog: stopped"; exit 0; }
    grep -aE "\[satdog\]" "$LOG" | sed "s/^/  /"
    echo "Nodes:"; ros2 node list 2>/dev/null | sed "s/^/  /"
    rate=$(timeout 4 ros2 topic hz /scan 2>&1 | grep -m1 -oE "average rate: [0-9.]+")
    echo "Lidar: ${rate:-no scans}"
    echo -n "Obstacle stop: "; ros2 param get /satdog_safety obstacle_stop 2>/dev/null | grep -oE "True|False" || echo "satdog_safety not running"
    echo "Last ESP lines:"; esp_lines | tail -3 | sed "s/^/  /"
    ;;
  ports)    cd "$WS/src/satdog" && python3 -m satdog.ports ;;
  logs)     tail -f "$LOG" ;;
  esp)      tail -f "$LOG" | grep -a --line-buffered "ESP32:" | sed -u "s/.*ESP32: //" ;;

  # ---- servo ESP ----
  cmd)      shift; ros; send "$@" ;;
  stand|limp|show|f|b|s) ros; send "$1" ;;
  forward)  ros; send f ;;
  back)     ros; send b ;;
  speed|lift) ros; send "$1 $2" ;;
  console)  # type ESP commands one after another (stand, f, b, s, sel 0, on, +100 ...); Ctrl+D quits
    ros; echo "ESP console: type commands (help for the list), Ctrl+D to quit"
    while read -erp "esp> " line; do [ -n "$line" ] && send "$line"; done; echo
    ;;
  pins)     # guided multimeter test: one GPIO at a time, then all together
    ros
    pins=(25 26 32 33 16 17 18 19); names=("FL hip" "FL knee" "FR hip" "FR knee" "RL hip" "RL knee" "RR hip" "RR knee")
    echo "Multimeter on DC volts, black probe on ESP GND. Keep the red probe off EN and 3V3."
    echo "Servos limp: every pin should read 0.00 V."; send limp >/dev/null
    for i in "${!pins[@]}"; do
      send limp >/dev/null; send "sel $i" >/dev/null; send on | grep -v Selected
      ask "[$((i+1))/8] ${names[$i]}: GPIO ${pins[$i]} should read ~0.25 V (all others 0 V). What do you read? (Enter to skip)"
      results[i]="GPIO ${pins[$i]} (${names[$i]}): ${REPLY:-skipped}"
    done
    send stand >/dev/null
    ask "All pins on (stand): every GPIO ~0.25 V. Any that isn't? (Enter if all OK)"
    results+=("stand, all pins: ${REPLY:-OK}")
    send limp >/dev/null
    echo; echo "Results (servos limp again):"; printf '  %s\n' "${results[@]}"
    ;;

  # ---- Lidar safety stop ----
  safety)   # satdog safety on|off   (while running; satdog start obstacle_stop:=false to start with it off)
    ros
    case "$2" in
      on)  ros2 param set /satdog_safety obstacle_stop true; ros2 param set /satdog_voice obstacle_stop true 2>/dev/null ;;
      off) ros2 param set /satdog_safety obstacle_stop false; ros2 param set /satdog_voice obstacle_stop false 2>/dev/null ;;
      *)   ros2 param get /satdog_safety obstacle_stop ;;
    esac
    ;;
  obstacles) ros; ros2 topic echo /satdog/obstacles --field data ;;
  rviz)     ros; rviz2 -d "$WS/install/satdog/share/satdog/rviz/satdog.rviz" ;;

  *)
    cat <<'EOF'
satdog start [args]   start everything (args: voice:=false lidar:=false obstacle_stop:=false rviz:=true ...)
satdog stop           stop everything
satdog restart [args] stop, then start
satdog status         what's running, ports, Lidar rate, safety stop, last ESP lines
satdog ports          which USB port is the Lidar / servo ESP
satdog logs           follow the full log      satdog esp   follow only what the ESP prints

Servo ESP (each prints the ESP's answer):
satdog stand | limp | show | forward | back | s      stand up, go limp, show calibration, walk, stop
satdog speed 2.0      step cycle 0.65 s x 2.0     satdog lift 40    foot lift 20 / 40 / 60 mm
satdog cmd <text>     any ESP command, e.g. satdog cmd sel 0  /  satdog cmd +100
satdog console        type ESP commands interactively
satdog pins           guided multimeter test of all 8 servo pins

Lidar:
satdog safety on|off  Lidar stops forward/backward walking when something is too close (default on)
satdog obstacles      nearest obstacle per direction, live
satdog rviz           open rviz2 with the Lidar view
EOF
    ;;
esac
