# audi_car_ros

ROS 2 software for an Audi Autonomous Driving Cup (AADC) 1:8 model car. It talks to the **unmodified** Arduino
firmware over its original serial protocol and exposes the car through standard ROS 2 interfaces
(`/ackermann_cmd`, `/cmd_vel`, `sensor_msgs`).

> **Safety.** This software moves a real vehicle. Read [docs/safety_and_operation.md](docs/safety_and_operation.md)
> first. The throttle is locked by default; the propulsion switch is the only stop for an ESC neutral-trim fault.
> Test with the wheels raised.

## Supported platforms

| Branch | OS | ROS 2 | Python | Typical computer |
|---|---|---|---|---|
| `jazzy` (default) | Ubuntu 24.04 | Jazzy | 3.12 | development laptop |
| `foxy` | Ubuntu 20.04 (JetPack 5.1.3) | Foxy (end-of-life) | 3.8 | Jetson AGX Xavier on the car |

Both branches have the same nodes, topics, parameters, calibration and safety behaviour.

**Hardware:** AADC 1:8 car with its Arduino boards (firmware 5): role 4 actuator (steering servo, ESC, lights),
role 3 battery, role 5 rear/side ultrasonic, role 6 IMU and wheel encoders. Optional: Slamtec RPLIDAR A2M8.

## Installation

Install ROS 2 ([Jazzy](https://docs.ros.org/en/jazzy/Installation.html) /
[Foxy](https://docs.ros.org/en/foxy/Installation.html)) and colcon, then:

```bash
mkdir -p ~/audi_ws && cd ~/audi_ws
git clone -b jazzy https://github.com/jithus9947/audi_car_ros.git    # -b foxy on Ubuntu 20.04
cd audi_car_ros
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select audi_car_ros
source install/setup.bash
colcon test --packages-select audi_car_ros && colcon test-result   # optional regression tests
sudo usermod -aG dialout "$USER"   # serial access to the Arduinos and the LiDAR; log in again
```

Dependencies (resolved by rosdep from `package.xml`): `rclpy`, `std_msgs`, `std_srvs`, `sensor_msgs`,
`geometry_msgs`, `ackermann_msgs`, `diagnostic_msgs`, `launch_ros`, `robot_state_publisher`, `python3-serial` (≥ 3.3). Optional:
`rviz2`, `rqt`, `rplidar_ros` (LiDAR). See [requirements.txt](requirements.txt) for non-ROS Python packages.

Recommended in every terminal on the vehicle computer (keeps DDS discovery local, avoids 0.3 s stalls):

```bash
export ROS_LOCALHOST_ONLY=1                       # Foxy
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST    # Jazzy
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
```

## Configuration

1. Identify each board (request-only, sends no motion):
   `ros2 run audi_car_ros identification_node --ros-args -p hardware:=serial -p serial_port:=/dev/serial/by-path/<board> -p expected_role:=0 -p dtr:=true -p rts:=true`
2. Copy `src/audi_car_ros/config/actuation.yaml` and `sensors.yaml` outside the repository, enter the serial
   paths and set `enabled: true` for fitted sensors. The other values are this car's measured calibration.
3. Keep `throttle_locked: true` until the stop check in [docs/safety_and_operation.md](docs/safety_and_operation.md)
   is done. Details: [docs/hardware_setup.md](docs/hardware_setup.md).

## Nodes

| Executable | Function | Run |
|---|---|---|
| `actuation_node` | only owner of the role-4 actuator: steering, motor, lights, priority, 250 ms timeout, latched e-stop | `ros2 run audi_car_ros actuation_node --ros-args --params-file <actuation.yaml> -p serial_port:=<role-4>` |
| `teleop_node` | keyboard driving in its own terminal (W/S, A/D, Space neutral, Q e-stop; 180 ms deadman) | `ros2 run audi_car_ros teleop_node --ros-args -p throttle_limit:=15.0 -p steering_limit:=100.0` |
| `identification_node` | request-only board identification | see Configuration |
| `ultrasonic_node` | role 5, `sensor_msgs/Range` (m) | `ros2 run audi_car_ros ultrasonic_node --ros-args --params-file <sensors.yaml> -p enabled:=true -p serial_port:=<role-5>` |
| `ego_motion_node` | role 6, IMU, wheel ticks, measured speed (m/s) | same pattern, `<role-6>` |
| `battery_node` | role 3, battery voltages | same pattern, `<role-3>` |
| `dashboard` | HTTP API on `127.0.0.1:8088` for browser/Android (200 ms deadman) | `ros2 run audi_car_ros dashboard` |

## Launch files

| Command | Starts |
|---|---|
| `ros2 launch audi_car_ros actuation.launch.py config:=<actuation.yaml> serial_port:=<role-4>` | `actuation_node` |
| `ros2 launch audi_car_ros sensors.launch.py config:=<sensors.yaml> enabled:=true` | ultrasonic, ego-motion, battery |
| `ros2 launch audi_car_ros vehicle.launch.py serial_port:=<role-4> sensors:=true` | actuation + sensors |
| `ros2 launch audi_car_ros lidar.launch.py [serial_port:=...]` | `rplidar_ros` → `/scan` |
| `ros2 launch audi_car_ros visualization.launch.py rviz:=true` | `robot_state_publisher` + RViz2 (read-only) |

No launch file sends a motion command. Keyboard teleop always runs in its own terminal.

## ROS interfaces (summary)

```bash
ros2 topic echo /vehicle_actuation/state                      # starting → ready (≈ 13 s) / stopped
ros2 topic pub -r 20 /ackermann_cmd ackermann_msgs/msg/AckermannDrive "{speed: 0.0, steering_angle: 0.1}"
ros2 topic pub --once /vehicle_actuation/emergency_stop std_msgs/msg/Bool "{data: true}"   # latched
```

- **Commands:** `/ackermann_cmd` (m/s, rad, + = left) or `/cmd_vel`, at ≥ 10 Hz. Speed is limited to the measured
  +0.75 / −0.53 m/s (15 % throttle). After a dropout a source must send zero before it can drive again.
- **Sensors:** `/ultrasonic/*`, `/imu/data_raw`, `/wheel/*`, `/vehicle/measured_speed_mps`, `/battery/*`, `/scan`.
- Full reference (topics, services, parameters, dashboard API, troubleshooting):
  [docs/ros_interfaces.md](docs/ros_interfaces.md).

## Vehicle-computer scripts and Android app

`scripts/` holds the Jetson process helpers used by the Android app's controller recovery
(`scripts/jetson_vehicle.sh controller | controller-stop | start | status | stop`); they enforce one controller per
actuator port. They are optional for plain ROS 2 use. `android_app/` is a Kotlin client that reaches the dashboard
through an SSH port forward; build instructions in [android_app/README.md](android_app/README.md).

## Verified state and limitations

Verified on the car: actuator, steering table, encoder, speed tables up to 15 %, stop paths (wheels raised), sensor
data, LiDAR. Measurements are in `calibration/`. Not verified: 20 % throttle, neutral hold after a dropout with the
motor running, Android reverse driving / recovery / safety mechanisms, sensor mounting poses, LiDAR orientation.
Open loop only.

## Origin and licence

The serial protocol was reconstructed from the original AADC host software (© Audi Electronics Venture GmbH); no
original code or firmware is included. Developed by Abhijith B with AI assistance (Anthropic Claude Code, OpenAI
Codex). MIT License ([LICENSE](LICENSE)); the Android Gradle wrapper is Apache-2.0.
