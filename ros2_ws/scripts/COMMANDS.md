# SatDog: ROS 2 command reference

Everything runs on the Orin (`ssh orin@10.168.21.22`). Every terminal needs ROS set up first:

```bash
source /opt/ros/humble/setup.bash && source ~/satdog_ws/install/setup.bash
```
(`~/.bashrc` already does this for new terminals on the Orin.)

## 0. The quick way: the `satdog` command

`satdog help` lists everything. The most useful:

| Do | Command |
|---|---|
| Start / stop / restart everything | `satdog start` · `satdog stop` · `satdog restart` |
| What's running, ports, Lidar rate, safety stop | `satdog status` |
| Stand, go limp, walk, stop | `satdog stand` · `satdog limp` · `satdog forward` · `satdog back` · `satdog s` |
| Any ESP command (prints the ESP's answer) | `satdog cmd sel 0` · `satdog cmd +100` · `satdog speed 2.0` |
| Type ESP commands interactively | `satdog console` |
| Guided multimeter test of all 8 servo pins | `satdog pins` |
| Lidar safety stop off / on (while running) | `satdog safety off` · `satdog safety on` |
| Start with the safety stop off | `satdog start obstacle_stop:=false` |
| Follow what the ESP prints | `satdog esp` |

The sections below are the raw `ros2` commands behind it.

## 1. Start and stop

| What | Command |
|---|---|
| Start everything (voice + face UI, servo bridge, Lidar) | `~/satdog_ws/run_satdog.sh` |
| Stop everything | `~/satdog_ws/stop_satdog.sh` |
| Servos + Lidar only, no voice/UI | `~/satdog_ws/run_satdog.sh voice:=false` |
| Without the Lidar | `~/satdog_ws/run_satdog.sh lidar:=false` |
| With rviz2 | `~/satdog_ws/run_satdog.sh rviz:=true` |
| See what's plugged in where | `cd ~/satdog_ws/src/satdog && python3 -m satdog.ports` |
| Watch the log of a background run | `tail -f /tmp/satdog.log` |

Launch options (combine freely, e.g. `run_satdog.sh voice:=false rviz:=true`):

| Option | Default | Meaning |
|---|---|---|
| `voice` | `true` | SatDog voice, face recognition and face UI |
| `servos` | `true` | Servo ESP bridge |
| `lidar` | `true` if a Lidar is found | Lidar driver + `/scan` |
| `rviz` | `false` | Open rviz2 with the Lidar view |
| `servo_port` | auto-detected | Force the ESP port, e.g. `/dev/ttyUSB1` |
| `lidar_port` | auto-detected | Force the Lidar port |
| `front_angle_deg` | `0.0` | Which Lidar angle is the dog's front (0, 90, -90, 180) |
| `ignore_below` | `0.25` | Lidar hits closer than this (m) are the dog's own body |
| `obstacle_stop` | `true` | `false`: the Lidar never stops or blocks walking (`ros2 param set /satdog_voice obstacle_stop false` while running) |

Ports are detected at start-up only: restart after plugging something in.

## 2. Servos (ESP32)

**Stand up first.** The servos are limp after power-up and after every ESP reset (which happens each
time SatDog starts). Walking is ignored until the dog is standing. Support the dog for first tests.

```bash
ros2 topic pub --once /robodog/command std_msgs/String "{data: stand}"
```

### Walk with commands
| Do | Command |
|---|---|
| Walk forward (until stopped, or 60 s) | `ros2 topic pub --once /robodog/command std_msgs/String "{data: f}"` |
| Walk backward | `ros2 topic pub --once /robodog/command std_msgs/String "{data: b}"` |
| **Stop** (back to standing) | `ros2 topic pub --once /robodog/command std_msgs/String "{data: s}"` |
| Go limp (dog drops: hold it) | `ros2 topic pub --once /robodog/command std_msgs/String "{data: limp}"` |
| Speed: step cycle 0.65 s × X (1.0 fastest ... 4.0) | `ros2 topic pub --once /robodog/command std_msgs/String "{data: speed 2.0}"` |
| Foot lift 20 / 40 / 60 mm | `ros2 topic pub --once /robodog/command std_msgs/String "{data: lift 40}"` |
| Print saved calibration | `ros2 topic pub --once /robodog/command std_msgs/String "{data: show}"` |
| Firmware's command list | `ros2 topic pub --once /robodog/command std_msgs/String "{data: help}"` |

- `lift 40` limits speed to 1.5 or slower; `lift 60` to 2.0 or slower (front shins pass ~8 mm from the chassis).
- Don't send the calibration commands (`sel`, `on`, `off`, `+10`, `flip`, `save` ...): those are for
  the mechanical team.
- **Emergency stop:** the BOOT button on the ESP32 makes all servos limp.

### Walk with velocity (`/cmd_vel`)
Only the sign of `linear.x` matters (speed is set with `speed X`). The bridge stops the dog if
`/cmd_vel` goes quiet for 1 s, so it has to keep arriving:

| Do | Command |
|---|---|
| Walk forward while this runs (Ctrl+C stops it, the dog stops 1 s later) | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.3}}"` |
| Walk backward | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: -0.3}}"` |
| Stop | `ros2 topic pub --once /cmd_vel geometry_msgs/Twist "{}"` |
| Keyboard driving (hold `i` forward, `,` backward, `k` stop) | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |

Turning isn't in the firmware yet: `angular.z` is ignored.

### Watch the ESP
```bash
ros2 topic echo /robodog/status          # every line the ESP32 prints
```

## 3. Voice

Talk to SatDog (button or Space, then speak). Moving by voice works in both modes:

| Say | Does |
|---|---|
| "Walk forward for 3 seconds" / "go back" | stands up if needed, then walks (default 3 s, max 15 s) |
| "Stop" | stops walking |
| "Stand up" | `stand` |
| "Switch to command mode" / "back to conversation mode" | only movement commands / normal chat (same as the screen button) |
| "SatDog, stop" or "wait" while it talks | interrupts it |
| "Stop SatDog" | ends the conversation |

Watch it from ROS:
```bash
ros2 topic echo /satdog/command     # last movement it carried out (forward, stop ...)
ros2 topic echo /satdog/people      # who the camera recognises
```

## 4. Lidar

| What | Command |
|---|---|
| Is it running? (~10 Hz) | `ros2 topic hz /scan` |
| Nearest obstacle per direction (m) | `ros2 topic echo /satdog/obstacles` |
| One raw scan | `ros2 topic echo --once /scan` |
| rviz2 over SSH, from the laptop | `ssh -Y orin@10.168.21.22 'source /opt/ros/humble/setup.bash && source ~/satdog_ws/install/setup.bash && LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d ~/satdog_ws/install/satdog/share/satdog/rviz/satdog.rviz'` |

**Safety stop:** walking forward or backward stops by itself when something is within 0.35 m in that
direction, and won't start toward something already that close. It only works while SatDog's voice
node is running (`voice:=true`); commands sent straight to `/robodog/command` bypass it.

**Calibrate "front":** stand in front of the dog and watch `/satdog/obstacles`. If your distance
shows as left/right/back, restart with `run_satdog.sh front_angle_deg:=90` (or `-90`, `180`).

## 5. Checking on things

| What | Command |
|---|---|
| Running nodes | `ros2 node list` |
| Topics and their types | `ros2 topic list -t` |
| Who publishes / listens to a topic | `ros2 topic info -v /cmd_vel` |
| A node's settings | `ros2 param dump /robodog_cmd_bridge` |
| Messages per second | `ros2 topic hz /scan` |
| Everything SatDog logs | `tail -f /tmp/satdog.log` |
| Speech-to-text server log | `tail -f /tmp/whisper-server.log` |

Nodes when everything runs: `/satdog_voice` (voice, face UI, safety stop), `/robodog_cmd_bridge`
(servo ESP), `/rplidar` (Lidar), plus a `static_transform_publisher` (Lidar position on the dog).
Pressing **Shut down** on the screen (or Esc) ends only `/satdog_voice`; the servo bridge and Lidar keep running.

## 6. Topics

| Topic | Type | Direction |
|---|---|---|
| `/robodog/command` | `std_msgs/String` | → ESP, sent as-is (`stand`, `f`, `b`, `s`, `speed X`, `lift N`, `limp`) |
| `/robodog/status` | `std_msgs/String` | ← ESP, each line it prints |
| `/cmd_vel` | `geometry_msgs/Twist` | → bridge: `linear.x` > 0.02 forward, < -0.02 backward, else stop |
| `/scan` | `sensor_msgs/LaserScan` | ← Lidar |
| `/satdog/obstacles` | `std_msgs/String` | JSON nearest obstacle (m): front, left, right, back |
| `/satdog/command` | `std_msgs/String` | last movement SatDog carried out |
| `/satdog/people` | `std_msgs/String` | JSON `{"people": [...], "unknown": n}` |
| `/satdog/heard` | `std_msgs/String` | transcripts (local voice version only) |
