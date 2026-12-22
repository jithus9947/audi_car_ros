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

Both branches share the same software source. The minimized layout has been built and tested on Jazzy; a clean Foxy build and the updated Android recovery layout on the Jetson remain unverified.

**Hardware:** AADC 1:8 car with its Arduino boards (firmware 5): role 4 actuator (steering servo, ESC, lights),
role 3 battery, role 5 rear/side ultrasonic, role 6 IMU and wheel encoders. Optional: Slamtec RPLIDAR A2M8.

## Installation

Install ROS 2 ([Jazzy](https://docs.ros.org/en/jazzy/Installation.html) /
[Foxy](https://docs.ros.org/en/foxy/Installation.html)) and colcon, then:

```bash
mkdir -p ~/audi_ws && cd ~/audi_ws
git clone -b jazzy https://github.com/jithus9947/audi_car_ros.git    # -b foxy on Ubuntu 20.04
cd audi_car_ros
source /opt/ros/jazzy/setup.bash   # use /opt/ros/foxy/setup.bash on Foxy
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
| `ros2 launch audi_car_ros vehicle.launch.py serial_port:=<role-4> sensors:=true` | actuation + sensors using installed package YAML; use separate launches above for external YAML |
| `ros2 launch audi_car_ros lidar.launch.py [serial_port:=...]` | `rplidar_ros` → `/scan` |
| `ros2 launch audi_car_ros visualization.launch.py rviz:=true` | `robot_state_publisher` + RViz2 (read-only) |

No launch file sends a motion command. Keyboard teleop always runs in its own terminal.


## Quick start by function

Run hardware nodes on the vehicle computer. In every terminal, source the appropriate ROS distribution and the built workspace, and use the same discovery settings described above. Replace the example configuration paths with your own absolute paths. The examples assume the boards have been identified and the propulsion switch is OFF; keep the throttle locked and follow the safety guide before any powered movement.

| What you want to do | Required executable(s) | Main ROS interface |
|---|---|---|
| Switch lights | `actuation_node` | `/vehicle_actuation/light_mask` |
| Steering or motor commands | `actuation_node` | `/ackermann_cmd`, `/cmd_vel` |
| Keyboard driving | `actuation_node` + `teleop_node` | `/vehicle_actuation/teleop_command_percent` |
| Rear/side distance readings | `ultrasonic_node` | `/ultrasonic/*` |
| IMU and wheel speed | `ego_motion_node` | `/imu/data_raw`, `/wheel/*`, `/vehicle/measured_speed_mps` |
| Battery readings | `battery_node` | `/battery/state`, `/battery/sensors_voltage` |
| Full web dashboard / Android telemetry and control | `dashboard` + `actuation_node` + all three sensor nodes | HTTP API and the topics above |
| LiDAR scan | external `rplidar_ros` driver | `/scan` |
| Robot model visualization | `robot_state_publisher` + optional RViz | robot description / TF |

### 1. Lights only

Start the actuator (role 4) in one terminal. Use your configured YAML and actual serial path; do not start a second actuator if one is already running.

```bash
ros2 launch audi_car_ros actuation.launch.py config:=/path/to/actuation.yaml serial_port:=/dev/serial/by-path/ACTUAL_ROLE_4
```

In another terminal, wait for the state to report ready, then publish the desired complete light mask:

```bash
ros2 topic echo /vehicle_actuation/state
# Stop echo with Ctrl-C before entering the next command.
ros2 topic pub --once /vehicle_actuation/light_mask std_msgs/msg/UInt8 "{data: 1}"
# All lights off:
ros2 topic pub --once /vehicle_actuation/light_mask std_msgs/msg/UInt8 "{data: 0}"
ros2 topic echo /vehicle_actuation/light_result
```

| Light | Mask (decimal) |
|---|---:|
| All off | 0 |
| Headlights | 1 |
| Brake | 4 |
| Left indicator | 8 |
| Right indicator | 16 |
| Hazard | 24 |
| Reverse | 32 |
| Headlights + hazard | 25 |

Masks are combined using bitwise OR. Inspect `/vehicle_actuation/light_state` and `/vehicle_actuation/light_result`; these report software state/result, not independent physical lamp feedback. No teleop or sensor node is needed for lights.

### 2. Ultrasonic readings only

```bash
ros2 run audi_car_ros ultrasonic_node --ros-args --params-file /path/to/sensors.yaml -p enabled:=true
```

The YAML must contain the actual role-5 serial path. In another terminal:

```bash
ros2 topic echo /ultrasonic/rear_center
ros2 topic echo /ultrasonic/side_left
ros2 topic hz /ultrasonic/rear_center
```

Other fitted channels: `rear_center_left`, `rear_center_right`, `side_right` under `/ultrasonic/`. All are `sensor_msgs/msg/Range` in metres. No actuator is required.

These five channels are the ones physically verified on this vehicle. The protocol defines further ultrasonic identifiers (for example `rear_left`, `rear_right` and front sensors); they are not fitted or not verified here and should not be expected to publish.

### 3. IMU, encoders and measured speed

```bash
ros2 run audi_car_ros ego_motion_node --ros-args --params-file /path/to/sensors.yaml -p enabled:=true
```

Use the role-6 serial path in the YAML. In separate terminals as needed:

```bash
ros2 topic echo /imu/data_raw
ros2 topic echo /wheel/left_tach
ros2 topic echo /wheel/right_speed_mps
ros2 topic echo /vehicle/measured_speed_mps
```

The IMU supplies acceleration and angular velocity, not orientation. Wheel speed is in m/s; this node does not estimate an absolute vehicle pose.

### 4. Battery readings only

```bash
ros2 run audi_car_ros battery_node --ros-args --params-file /path/to/sensors.yaml -p enabled:=true
```

Use the role-3 serial path. Monitor:

```bash
ros2 topic echo /battery/state
ros2 topic echo /battery/sensors_voltage
ros2 topic echo /battery/sensors_cell1_voltage
```

Cell topics run from 1 to 6. The separate 2S propulsion pack is monitored externally, not by this node.

### 5. Full dashboard and Android

Start these three commands in separate vehicle-computer terminals, using the configured YAML files:

```bash
# Terminal 1: actuator, lights, steering and motor backend
ros2 launch audi_car_ros actuation.launch.py config:=/path/to/actuation.yaml serial_port:=/dev/serial/by-path/ACTUAL_ROLE_4
# Terminal 2: ultrasonic, IMU/encoders and battery
ros2 launch audi_car_ros sensors.launch.py config:=/path/to/sensors.yaml enabled:=true
# Terminal 3: dashboard HTTP server
ros2 run audi_car_ros dashboard
```

The sensor launch enables all three sensor nodes, so use individual commands instead if a board is absent. The dashboard can run alone, but missing publishers mean missing telemetry or unavailable control. Keyboard teleop, LiDAR and identification are not dashboard prerequisites.

Open http://127.0.0.1:8088 on the vehicle computer, or forward the port from a laptop:

```bash
ssh -N -L 8088:127.0.0.1:8088 USER@VEHICLE_HOST
```

Then open http://127.0.0.1:8088 on the laptop. Android uses the same dashboard backend via its SSH connection. Do not expose the dashboard directly to the network.

### 6. Keyboard, LiDAR and ROS inspection

For keyboard driving, first start the actuator as above, then run in a separate terminal:

```bash
ros2 run audi_car_ros teleop_node --ros-args -p throttle_limit:=15.0 -p steering_limit:=100.0
```

Keep propulsion off for initial checks. Do not run competing motion sources. For LiDAR, install the optional driver and use the actual LiDAR serial path:

```bash
ros2 launch audi_car_ros lidar.launch.py serial_port:=/dev/serial/by-path/ACTUAL_LIDAR
ros2 topic echo /scan
```

Inspect the running system without sending motion:

```bash
ros2 pkg executables audi_car_ros
ros2 node list
ros2 topic list -t
ros2 service list -t
ros2 node info /vehicle_actuation
ros2 topic info /vehicle_actuation/light_mask
```

Emergency stop (latched until actuator restart):

```bash
ros2 service call /vehicle_actuation/stop std_srvs/srv/Trigger "{}"
```

The physical propulsion switch remains essential. See [safety and operation](docs/safety_and_operation.md) and the [complete ROS interface reference](docs/ros_interfaces.md) for message types, units, parameters, command priorities and troubleshooting.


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
