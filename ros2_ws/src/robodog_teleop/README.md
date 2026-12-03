# Robodog – ROS 2 control (Jetson Orin Nano, ROS 2 Humble)

This folder controls the robodog from ROS 2. The ESP32 on the robot runs the gait. The Jetson only sends it short text commands over USB (`f`, `b`, `s`, `stand`, `lift 40` …).

```
Jetson (ROS 2 Humble)                         USB cable                  ESP32 on the robot
/cmd_vel  ─┐                                                              gait tables + 8 servos
           ├─► robodog_cmd_bridge node ── /dev/ttyUSB0, 115200 ──────►   "f" / "b" / "s" / "stand" …
/robodog/command ─┘        │
                           └─► /robodog/status  (every line the ESP32 prints)
```

## What's in the folder

| Path | What it is | Changes when the gait changes? |
|---|---|---|
| `ros2_ws/src/robodog_teleop/` | The ROS 2 package (Python, `ament_python`) | **No** |
| `firmware/robodog_fwdback_k100lift60_esp32/src/main.cpp` | ESP32 program | Yes |
| `firmware/robodog_fwdback_k100lift60_esp32/include/gait_tables_k100_lift3.h` | Gait angle tables | Yes |
| `firmware/.../platformio.ini` | PlatformIO build settings (board `esp32dev`) | No |

When we update the walking code, only `main.cpp` and the gait table header get replaced. The ROS package stays the same, so nothing needs rebuilding on the Jetson. The ESP32 is normally flashed from the mechanical team's laptop. The firmware is included here so you have the exact version and its command list.

---

## 1. One-time setup on the Jetson

```bash
mkdir -p ~/robodog_ws/src
cp -r ros2_ws/src/robodog_teleop ~/robodog_ws/src/

sudo apt update
sudo apt install -y python3-serial ros-humble-teleop-twist-keyboard

sudo usermod -aG dialout $USER

sudo apt remove -y brltty
```

- **`usermod`** gives your user access to the serial port. Log out and back in (or reboot) afterwards.
- **Removing `brltty`** is needed on Ubuntu 22.04: that package grabs CH340/CH341 USB-serial chips and the port disappears.

Build the package:

```bash
cd ~/robodog_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Add the two `source` lines to `~/.bashrc` so new terminals have them:

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/robodog_ws/install/setup.bash" >> ~/.bashrc
```

### Find the ESP32 port

Plug the ESP32 into the Jetson by USB, then run:

```bash
ls /dev/ttyUSB* /dev/ttyACM*
sudo dmesg | tail -20
```

It is usually `/dev/ttyUSB0`. If nothing shows up:
- Check that the cable carries data (some are charge-only).
- Check `dmesg` for `cp210x` or `ch341`. If the chip isn't recognised, the JetPack kernel may be missing that USB-serial driver.

---

## 2. Run it

**Terminal 1 – bridge node:**
```bash
ros2 launch robodog_teleop robodog.launch.py serial_port:=/dev/ttyUSB0
```

Without the launch file:
```bash
ros2 run robodog_teleop cmd_bridge --ros-args -p serial_port:=/dev/ttyUSB0
```

You should see `opened /dev/ttyUSB0 @ 115200` followed by the ESP32's start-up line. Opening the port resets the ESP32; that is normal. **All servos start limp.**

**Terminal 2 – stand up first** (the robot ignores walking until it is standing):
```bash
ros2 topic pub --once /robodog/command std_msgs/String "{data: stand}"
```

**Terminal 2 – keyboard teleop:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Key | Action |
|---|---|
| `i` (hold) | walk forward |
| `,` (hold) | walk backward |
| `k` | stop |

Only the sign of `linear.x` matters. The walking speed is set with the `speed` command, not by how fast teleop says. If no `/cmd_vel` arrives for 1 s the bridge sends stop, so **hold the key down**. Releasing it stops the robot.

**Terminal 3 – watch what the ESP32 says:**
```bash
ros2 topic echo /robodog/status
```

---

## 3. All commands (`/robodog/command`)

Send any of these with:

```bash
ros2 topic pub --once /robodog/command std_msgs/String "{data: <command>}"
```

| Command | Effect |
|---|---|
| `stand` | Move smoothly (1 s) to the standing pose. Do this first. |
| `f` | Walk forward (keeps walking until `s`, or auto-stops after 60 s) |
| `b` | Walk backward |
| `s` | Stop and return to standing |
| `limp` | All servos off (robot drops; hold or support it) |
| `speed X` | Step cycle = 0.65 s × X. Range 1.0 (fastest) to 4.0. Default 1.5 |
| `lift 20` | Normal foot lift, 20 mm (default). Allowed speed 1.0 or slower |
| `lift 40` | Foot lift 40 mm. Speed is forced to 1.5 or slower |
| `lift 60` | Foot lift 60 mm. Speed is forced to 2.0 or slower. **Caution:** front shins pass about 8 mm from the chassis |
| `show` | Print the saved calibration |
| `help` | Print the command list |

- **`lift` changes:** they blend in smoothly (one level per second) and are safe to send while walking.
- **Calibration commands** (`sel N`, `on`, `off`, `+10`, `-10`, `+1`, `-1`, `nudge`, `flip`, `save`) are for the mechanical team. Please don't send them. The calibration is stored on the ESP32 and is not affected by ROS.

**Example sequence:**
```bash
ros2 topic pub --once /robodog/command std_msgs/String "{data: stand}"
ros2 topic pub --once /robodog/command std_msgs/String "{data: speed 2.0}"
ros2 topic pub --once /robodog/command std_msgs/String "{data: lift 40}"
ros2 topic pub --once /robodog/command std_msgs/String "{data: f}"
ros2 topic pub --once /robodog/command std_msgs/String "{data: s}"
```

---

## 4. Topics and parameters

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | in. `linear.x > 0.02` → forward, `< -0.02` → backward, otherwise stop |
| `/robodog/command` | `std_msgs/String` | in. Sent to the ESP32 as-is |
| `/robodog/status` | `std_msgs/String` | out. Every line the ESP32 prints |

These parameters are in `config/robodog.yaml` and can be overridden with `-p` or a launch argument:

| Parameter | Default | Meaning |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | ESP32 USB port |
| `baud` | `115200` | Must match the firmware |
| `deadband` | `0.02` | m/s below which `/cmd_vel` means stop |
| `timeout` | `1.0` | s without `/cmd_vel` before auto-stop |

Turning is not in this firmware yet. `angular.z` is ignored.

---

## 5. Safety

- Servos are **limp at power-up** and after every ESP32 reset. Nothing moves until `stand`.
- The **BOOT button** on the ESP32 makes all servos limp immediately (e-stop).
- Walking **auto-stops after 60 s**. Send `f` or `b` again to continue.
- When the bridge node is stopped (Ctrl+C), it sends `s`.
- **Try new settings with the robot lifted off the ground first**, especially `lift 60`.
- The servos run on a separate 19.2–25.2 V supply. USB alone powers only the ESP32.

---

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `Permission denied` on `/dev/ttyUSB0` | `sudo usermod -aG dialout $USER`, then log out and back in |
| Port vanishes a second after plugging in | `sudo apt remove brltty` |
| `pyserial missing` | `sudo apt install python3-serial` |
| `not connected - dropped 'f'` | Wrong port, or the cable is unplugged. The node retries every 2 s |
| `Unknown command - type help` on status | Typo in the command, or an older firmware on the ESP32 |
| Robot doesn't walk on `f` | Send `stand` first. Check that the servo power supply is on |
| Teleop stops after a moment | Hold the key; releasing it triggers the 1 s stop |

---

## 7. (Optional) Flashing the ESP32 from the Jetson

This is normally done by the mechanical team. If needed:

```bash
pip3 install platformio
cd firmware/robodog_fwdback_k100lift60_esp32
pio run -t upload
pio device monitor -b 115200
```

Stop the ROS bridge node first, because only one program can hold the serial port. Flashing keeps the saved servo calibration.
