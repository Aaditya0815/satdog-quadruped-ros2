# SatDog — 8-DOF Linkage-Knee Autonomous Quadruped (ROS 2 Humble & Jetson Orin)

<p align="center">
  <img src="docs/media/satdog_build.jpg" alt="SatDog 8-DOF Quadruped Robot Build" width="460" />
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white" alt="ROS 2 Humble" />
  <img src="https://img.shields.io/badge/Compute-Jetson_Orin_Nano_Super-76B900?logo=nvidia&logoColor=white" alt="Jetson Orin Nano Super" />
  <img src="https://img.shields.io/badge/Sim-NVIDIA_Isaac_Sim_%7C_URDF-76B900" alt="Isaac Sim" />
  <img src="https://img.shields.io/badge/MCU-ESP32_PWM_Actuation-E7352C?logo=espressif&logoColor=white" alt="ESP32" />
  <img src="https://img.shields.io/badge/OS-Ubuntu_22.04_%2F_JetPack_6-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04" />
</p>

**SatDog** is a ~7.5 kg, carbon-fiber PLA (PLA-CF) **8-DOF linkage-knee quadruped robot** built around an **NVIDIA Jetson Orin Nano Super** running **ROS 2 Humble** and an **ESP32** real-time PWM servo controller. This repository contains the ROS 2 Humble control workspace, closed-form leg kinematics & 4-bar knee-linkage solver, Isaac Sim / URDF model parity, LiDAR fail-safe obstacle gating, systemd edge deployment services, and JetPack 6 USB-serial kernel driver.

---

## System Architecture

```mermaid
flowchart TB
    subgraph Orin["NVIDIA Jetson Orin Nano Super (JetPack 6 / ROS 2 Humble)"]
        direction TB
        Teleop["Teleop / Web UI / Voice Interface<br/>(Whisper → Ollama Llama 3.2 → Piper)"]
        Gait["quad_controller (QuadPkg)<br/>Closed-Form IK + Gait Cycle"]
        Bridge["hardware_bridge / robodog_cmd_bridge<br/>4-Bar Linkage Solver & Serial Bridge"]
        Lidar["rplidar_ros (/scan @ 10 Hz)"]
        Safety["satdog_safety (/safety_stop)<br/>0.35 m Gating + 0.3 s Watchdog"]
        Ports["USB Auto-Detector (ports.py)"]

        Teleop -->|"/cmd_vel, /robodog/command"| Bridge
        Teleop -->|"/cmd_vel, /quad/mode"| Gait
        Gait -->|"/joint_command (8 DOF)"| Bridge
        Lidar -->|"/scan"| Safety
        Safety -->|"/safety_stop (latched)"| Bridge
    end

    subgraph Sim["Simulation"]
        Isaac["NVIDIA Isaac Sim / RViz2<br/>(quadruped_sim.urdf)"]
    end

    subgraph LowLevel["Low-Level Actuation & Hardware"]
        ESP["ESP32 Controller<br/>115200 baud UART (CH341)"]
        Servos["8× DS51160 24V Servos<br/>160 kg·cm (Hip + 4-Bar Knee Linkage)"]
        Power["24V 18Ah LiFePO4 (8S3P)<br/>XT60 PDB + 40A Fuse + 19V/5V Bucks"]

        ESP -->|"8× GPIO PWM"| Servos
        Power -->|"24V Direct"| Servos
        Power -->|"19V / 5V Regulated"| Orin
    end

    Gait -.->|"/joint_command"| Isaac
    Bridge -->|"USB Serial (CH341)"| ESP
```

---

## Key Technical Highlights

* **ROS 2 Humble Modular Control Stack (`ros2_ws/src/satdog`, `robodog_teleop`):**
  * Fail-safe **`satdog_safety`** node subscribing to 10 Hz RPLidar `/scan` data and publishing a latched `TRANSIENT_LOCAL` `/safety_stop` flag whenever an obstacle enters the 0.35 m front sector **or** scan data goes stale (>0.3 s).
  * **`robodog_cmd_bridge`** translating standard `geometry_msgs/Twist` (`/cmd_vel`) and high-level strings (`/robodog/command`) into 115200-baud UART commands for the ESP32 with configurable deadband and a 1.0 s communication watchdog.
  * Automatic USB port probing (`ports.py`) to disambiguate RPLidar (CP2102) and ESP32 (CH341) across reboots without brittle `/dev/ttyUSB*` ordering.
  * Built-in web control dashboard (`web_node.py`) and voice command router (`voice_node.py`, `voice_commands.py`) designed to interface with onboard edge AI (Whisper STT, Ollama `llama3.2:3b`, Piper TTS).

* **8-DOF Kinematics, 4-Bar Knee Linkage & Gait Cycle (`ros2_ws/src/QuadPkg`):**
  * Planar 2-DOF closed-form inverse kinematics (`150 mm` thigh & shin, `11 mm` foot radius, REP-103 convention: `+X` forward, `+Y` left, `+Z` up).
  * Analytical 4-bar linkage solver (`crank → coupler → bellcrank → conrod`) mapping desired knee flexion to drive-servo angles.
  * Sim-to-real parity: the same `quad_controller` ROS 2 node drives both **NVIDIA Isaac Sim** and the physical robot over `/joint_command`, accompanied by CAD-exported visual/collision URDFs and STL meshes.

* **Jetson Orin Edge Deployment (`ros2_ws/systemd`, `drivers/ch341`):**
  * Complete `systemd` target (`satdog.target`) orchestrating LiDAR, safety, TF, serial bridge, camera, voice, web, and Ollama services cleanly on boot.
  * Out-of-tree **CH341 USB-to-Serial kernel driver** (`drivers/ch341/`) for JetPack 6 / L4T kernels where the module is omitted by default, plus `brltty` conflict resolution and memory/dry-run validation tools (`ros2_ws/tools/`).

---

## Hardware & Bill of Materials Summary

| Subsystem | Component | Specification |
| :--- | :--- | :--- |
| **Edge Compute** | NVIDIA Jetson Orin Nano Super Dev Kit | 1024-core Ampere GPU, 6-core Cortex-A78AE, 8 GB LPDDR5, 67 TOPS AI, JetPack 6 (Ubuntu 22.04) |
| **Leg Actuators** | 8× DS51160 / RDS51160 Digital Servos | 24V, 160 kg·cm stall torque, CNC metal gears, dual ball bearings (hip direct + 4-bar knee drive) |
| **Low-Level MCU** | ESP32 Development Board | 115200-baud USB UART link, 8-channel hardware PWM gait & servo output |
| **Perception** | RPLidar 2D LiDAR + YDLidar HP60C Depth Camera | 10 Hz `/scan` obstacle avoidance + structured-light RGB-D camera |
| **Orientation** | BNO085 9-DOF IMU | Onboard sensor fusion orientation breakout |
| **Audio I/O** | Seeed Studio ReSpeaker Lite + 8Ω 5W Speaker | USB 2-mic array for onboard voice interaction |
| **Power System** | 25.6V (24V) 18,000 mAh LiFePO4 (8S3P) | XT60 PDB, 40A inline blade fuse, 24V→19V buck (Orin) & 24V→5V buck (logic/sensors) |
| **Structure** | 3D-Printed PLA-CF Chassis & Linkages | Carbon-fiber reinforced PLA, ~7.5 kg total system mass |

---

## Repository Structure

```text
satdog-quadruped-ros2/
├── docs/
│   └── media/
│       └── satdog_build.jpg            # Physical 8-DOF quadruped build
├── drivers/
│   └── ch341/                          # JetPack 6 CH341 USB-serial kernel module source
└── ros2_ws/
    ├── src/
    │   ├── QuadPkg/                    # 8-DOF kinematics, 4-bar linkage, gait controller, URDF & Isaac Sim
    │   ├── satdog/                     # Safety node, obstacle logic, USB port prober, voice & web ROS 2 nodes
    │   └── robodog_teleop/             # /cmd_vel -> ESP32 serial gait bridge & launch files
    ├── firmware/
    │   └── robodog_fwdback_k100lift60_esp32/  # Reference PlatformIO ESP32 PWM gait firmware
    ├── systemd/                        # Headless Jetson Orin systemd service units & satdog.target
    ├── scripts/                        # Bring-up, CLI helper (satdog.sh), hotspot & env template
    └── tools/                          # Memory benchmark & LiDAR safety dry-run verification scripts
```

---

## ROS 2 Interface Overview

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | Linear/angular velocity commands from teleop, voice, web UI, or future Nav2 stack |
| `/robodog/command` | `std_msgs/String` | Direct locomotion commands (`stand`, `f`, `b`, `s`, `speed X`, `lift 20/40/60`, `limp`) |
| `/robodog/status` | `std_msgs/String` | Real-time telemetry & command acknowledgements from ESP32 |
| `/joint_command` | `sensor_msgs/JointState` | 8-DOF target joint angles (`{fl,fr,rl,rr}_{hip,knee}`) to Isaac Sim or hardware bridge |
| `/joint_states` | `sensor_msgs/JointState` | Measured (Isaac Sim) or estimated (open-loop bridge) joint state feedback |
| `/scan` | `sensor_msgs/LaserScan` | 2D LiDAR scan stream at 10 Hz (`laser` frame) |
| `/safety_stop` | `std_msgs/Bool` | Latched fail-safe obstacle stop signal from `satdog_safety` |
| `/satdog/obstacles` | `std_msgs/String` | JSON nearest obstacle distances `{front, left, right, back}` in meters |

---

## Quick Start (Ubuntu 22.04 / ROS 2 Humble)

### 1. Build the ROS 2 Workspace
```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2. Verify Kinematics, URDF & Safety Tests (No Hardware Required)
```bash
# Validate robot mass, COM, linkage geometry, and gait range
ros2 run QuadPkg check_robot

# Run LiDAR safety node unit tests
pytest ros2_ws/src/satdog/test/test_safety.py
```

### 3. Jetson Orin Hardware Bring-Up
```bash
# One-time serial port permissions & CH341 conflict fix on Ubuntu 22.04
sudo usermod -aG dialout $USER
sudo apt remove -y brltty

# Launch full stack (or servos + LiDAR only)
ros2 launch satdog satdog.launch.py
ros2 launch robodog_teleop robodog.launch.py serial_port:=/dev/ttyUSB0
```
For full Jetson Orin CLI usage, calibration procedures, and Isaac Sim setup, see [`ros2_ws/scripts/COMMANDS.md`](ros2_ws/scripts/COMMANDS.md) and [`ros2_ws/src/QuadPkg/docs/README.md`](ros2_ws/src/QuadPkg/docs/README.md).

---

## Credits

Developed collaboratively as part of the **SatDog Robotics Team**, spanning mechanical CAD & 3D fabrication, embedded ESP32 firmware, edge AI perception/voice systems, and ROS 2 / Jetson Orin robotics integration.
