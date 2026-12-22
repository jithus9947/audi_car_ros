# audi_car_ros

ROS 2 software for an Audi Autonomous Driving Cup (AADC) 1:8 model car. It replaces the original ADTF stack,
talks to the **unmodified** Arduino firmware over its original serial protocol, and exposes the car through
standard ROS 2 interfaces (`/ackermann_cmd`, `/cmd_vel`, `sensor_msgs`).

> **Safety.** This software moves a real vehicle. Read [docs/safety_and_operation.md](docs/safety_and_operation.md)
> first. The throttle is locked by default; the propulsion switch is the only stop for an ESC neutral-trim fault.

## Supported platforms

| Branch | Platform | Status |
|---|---|---|
| `jazzy` | Ubuntu 24.04, ROS 2 Jazzy | development laptop; isolated build and tests pass |
| `foxy` | Ubuntu 20.04, ROS 2 Foxy (end-of-life), Python 3.8 | runs on the car's Jetson AGX Xavier (JetPack 5.1.3) |

## Hardware

Audi AADC 1:8 car with its Arduino boards (firmware 5): role 4 actuator (steering servo, ESC, lights),
role 3 battery voltages, role 5 rear/side ultrasonic, role 6 IMU and wheel encoders. Optional: Slamtec
RPLIDAR A2M8, Basler daA1280-54uc front camera. Details: `audi_car_documentation`, section 2.

## Repository structure

| Path | Content |
|---|---|
| `src/audi_car_ros/` | ROS 2 package: nodes, `launch/`, `config/` (YAML), `description/` (URDF), `rviz/`, `test/` |
| `android_app/` | Android client (Kotlin) |
| `calibration/` | recorded calibration and stop-test data |
| `ros_link.py`, `lidar_stream.py` | laptop ↔ vehicle computer link over SSH |
| `jetson_vehicle.sh`, `controller_lib.sh`, `start_keyboard.sh`, `lidar.sh` | vehicle-computer process management (controller exclusivity; used by the Android recovery function) |
| `speed_command.py`, `speed_recorder.py`, `dropout_test.py` | test and calibration tools |
| `docs/` | node reference, interfaces, hardware setup, safety, troubleshooting |

## Installation

See [INSTALL.md](INSTALL.md): apt/rosdep dependencies, `colcon build`, hardware configuration.

## Architecture

```
 command sources                       software controller                     physical interface
 teleop_node ─┐                     ┌───────────────────────────┐
 dashboard ───┤ percent / m/s, rad  │ actuation_node             │  USB serial  ┌──────────────┐
 /ackermann_cmd ─┼───────────────────▶│ priority, 250 ms timeout,   │─────────────▶│ Arduino role 4│─ servo, ESC
 /cmd_vel ────┤                     │ neutral hold, calibration,  │              └──────────────┘
 RQT ─────────┘                     │ latched e-stop              │
                                    └───────────────────────────┘
 ultrasonic_node / ego_motion_node / battery_node ◀── USB serial ── Arduino roles 5 / 6 / 3
 rplidar driver ◀── USB serial ── RPLIDAR          RViz2 / RQT: read-only visualization
```

| Node (executable) | Function | Hardware |
|---|---|---|
| `actuation_node` | steering + motor + lights; the only actuator owner | role 4 |
| `teleop_node` | keyboard commands | – |
| `identification_node` | request-only board identification | any board |
| `ultrasonic_node` | distance (`Range`, m) | role 5 |
| `ego_motion_node` | IMU, wheel ticks, measured speed (m/s) | role 6 |
| `battery_node` | battery voltages | role 3 |
| `dashboard` | HTTP API for browser/Android (`127.0.0.1:8088`) | – |
| `rplidar_ros` (external) | `/scan` | RPLIDAR |

Per-node topics, parameters, run commands and expected output: [docs/nodes.md](docs/nodes.md);
message-level reference: [docs/ros_interfaces.md](docs/ros_interfaces.md).

## Operation

```bash
ros2 launch audi_car_ros vehicle.launch.py serial_port:=/dev/serial/by-path/<role-4> sensors:=true
ros2 run audi_car_ros teleop_node --ros-args -p throttle_limit:=15.0 -p steering_limit:=100.0   # keyboard, own terminal
ros2 topic pub -r 20 /ackermann_cmd ackermann_msgs/msg/AckermannDrive "{speed: 0.0, steering_angle: 0.1}"
ros2 topic pub --once /vehicle_actuation/emergency_stop std_msgs/msg/Bool "{data: true}"
ros2 launch audi_car_ros visualization.launch.py rviz:=true
ros2 launch audi_car_ros lidar.launch.py
```

- **Motor and steering:** `/ackermann_cmd` (speed m/s, steering angle rad, + = left) at ≥ 10 Hz. Speeds are limited
  to the measured +0.75 / −0.53 m/s (15 % throttle); a source that drops out must send zero before it can drive again.
- **Sensors:** `/ultrasonic/*`, `/imu/data_raw`, `/wheel/*`, `/vehicle/measured_speed_mps`, `/battery/*`, `/scan`.
- **Cameras:** front camera streaming is verified on the vehicle computer but not yet part of this branch.
- **Android:** the app connects over SSH to the dashboard; API in [ANDROID_BACKEND_HANDOVER.md](ANDROID_BACKEND_HANDOVER.md).
  Steering and forward driving through the app are user-confirmed, not formally recorded.

## Verified state and known limitations

Verified on the car: actuator, steering table, encoder, speed tables up to 15 %, stop paths (wheels raised), sensor
data, LiDAR. Not verified: 20 % throttle, neutral hold after a dropout with the motor running, Android reverse
driving / recovery / safety mechanisms, sensor mounting poses, LiDAR orientation. Open loop only.
Current state: [CONTINUATION.md](CONTINUATION.md); history: [CHANGELOG.md](CHANGELOG.md).

## Origin and licence

The serial protocol was reconstructed from the original AADC host software (© Audi Electronics Venture GmbH); no
original code or firmware is included. Developed by Abhijith B with AI assistance (Anthropic Claude Code, OpenAI
Codex). Licensed under the MIT License ([LICENSE](LICENSE)); the Android Gradle wrapper is Apache-2.0.
