# Node and launch reference

All executables belong to the package `audi_car_ros` unless stated otherwise. Commands assume a built and
sourced workspace (`source install/setup.bash`). Hardware nodes run on the computer that has the USB devices
(on this car: the Jetson). Topics and parameters in detail: [ros_interfaces.md](ros_interfaces.md).

## What runs where

| Layer | Component | Role |
|---|---|---|
| Physical interface | Arduino boards (original firmware 5) | role 4 drives servo/ESC/lights; roles 3, 5, 6 send measurements |
| Hardware nodes | `actuation_node`, `ultrasonic_node`, `ego_motion_node`, `battery_node`, `identification_node` | the only processes that open the Arduino serial ports (one owner per port) |
| Software controller | inside `actuation_node` | source priority, timeouts, neutral hold, calibration tables, e-stop |
| Command sources | `teleop_node`, dashboard, `/ackermann_cmd`, `/cmd_vel`, RQT | publish commands; never touch hardware |
| Visualization | `robot_state_publisher` + RViz2, RQT | read-only |

## Which nodes for which task

| Task | Required | Optional |
|---|---|---|
| Steering/motor control with Ackermann or `cmd_vel` | `actuation_node` | `ego_motion_node` (measured speed) |
| Keyboard driving | `actuation_node`, `teleop_node` | sensors |
| Browser / Android driving | `actuation_node`, `dashboard` | sensors (telemetry in the app) |
| Speed feedback | `ego_motion_node` (encoders); the actuator does **not** need it (open loop) | |
| Monitoring | any of `ultrasonic_node`, `ego_motion_node`, `battery_node` | RQT, RViz |
| LiDAR | `rplidar_ros` driver via `lidar.launch.py` | RViz |
| Board identification | `identification_node` (nothing else may own the port) | |

`vehicle.launch.py` starts everything needed for ROS control (actuator + sensors). Keyboard teleop needs its
own terminal, so it is never part of a launch file. No launch file sends a motion command.

## Nodes

### `actuation_node` (node name `/vehicle_actuation`)
- **Purpose:** the only writer to the role-4 actuator Arduino: steering servo, ESC throttle, lights, watchdog, e-stop.
- **Hardware:** role-4 board, USB serial 115200 8N1, DTR/RTS on; `pyserial`.
- **Inputs/outputs:** see ros_interfaces.md (5 command topics with priority, `emergency_stop`, `stop`, `light_mask`;
  `state`, `diagnostics`, `light_state`, `light_result`). Units: throttle/steering in percent, speed m/s, angle rad (+left).
- **Key parameters:** `serial_port`, `throttle_locked` (default true), `throttle_limit` 15, `command_timeout` 0.25 s.
- **Run:** `ros2 run audi_car_ros actuation_node --ros-args --params-file <actuation.yaml> -p serial_port:=/dev/serial/by-path/<role-4>`
- **Launch:** `ros2 launch audi_car_ros actuation.launch.py serial_port:=/dev/serial/by-path/<role-4>`
- **Expected output:** `/vehicle_actuation/state` goes `starting` → `ready` after about 13 s; diagnostics report firmware 5.
- **Limits:** open loop; throttle ≤ 15 %; angle commands limited to the measured ±40 % raw range; e-stop needs a node restart.

### `teleop_node`
- **Purpose:** keyboard driving in its own terminal (W/S throttle, A/D steering, Space neutral, Q e-stop).
- **Companions:** `actuation_node`. **Publishes:** `/vehicle_actuation/teleop_command_percent`, `/vehicle_actuation/emergency_stop`.
- **Parameters:** `throttle_limit`, `steering_limit`, `throttle_step`, `step`, `throttle_ramp_pct_per_s` (10), `steering_ramp_pct_per_s` (40).
- **Run:** `ros2 run audi_car_ros teleop_node --ros-args -p throttle_limit:=15.0 -p steering_limit:=100.0`
- **Limits:** needs an interactive terminal (180 ms deadman per key); over SSH, key-repeat latency applies.

### `identification_node`
- **Purpose:** request-only board identification (sends only info-request frames).
- **Run:** `ros2 run audi_car_ros identification_node --ros-args -p hardware:=serial -p serial_port:=/dev/serial/by-path/<board> -p expected_role:=0 -p dtr:=true -p rts:=true`
- **Expected output:** `board_role=N firmware_version=5`. Roles on this car: 3, 4, 5, 6.

### `ultrasonic_node` (role 5), `ego_motion_node` (role 6), `battery_node` (role 3)
- **Purpose:** publish raw sensor data; disabled until `enabled: true` and a serial path are set.
- **Topics:** `/ultrasonic/*` (`Range`, m); `/imu/data_raw` (`Imu`), `/wheel/*`, `/vehicle/measured_speed_mps` (m/s);
  `/battery/*` (V, `BatteryState`).
- **Run (one):** `ros2 run audi_car_ros ego_motion_node --ros-args --params-file <sensors.yaml> -p enabled:=true -p serial_port:=/dev/serial/by-path/<role-6>`
- **Launch (all):** `ros2 launch audi_car_ros sensors.launch.py config:=<sensors.yaml> enabled:=true`
  (on Foxy a node-specific `enabled` in the YAML overrides the launch argument: set it in the YAML).
- **Expected output (measured 2026-12-15):** ultrasonic ≈ 29.7 Hz, IMU ≈ 37 Hz, wheel ≈ 40 Hz, battery ≈ 2 Hz.
- **Limits:** sensor mounting poses not surveyed; IMU publishes no orientation.

### `dashboard`
- **Purpose:** HTTP API for the browser and the Android app on `127.0.0.1:8088`; publishes `/vehicle_actuation/command_percent`.
- **Run:** `ros2 run audi_car_ros dashboard` (port from `AUDI_DASHBOARD_PORT`, default 8088; binds to 127.0.0.1 only).
  Reach it only through an SSH port forward, e.g. `ssh -N -L 8088:127.0.0.1:8088 <vehicle-host>`.
- **Companions:** `actuation_node` (driving); sensor nodes for telemetry. Its own 200 ms deadman sends neutral.
- **API:** [../ANDROID_BACKEND_HANDOVER.md](../ANDROID_BACKEND_HANDOVER.md).

### LiDAR (`rplidar_ros`, external package)
- **Launch:** `ros2 launch audi_car_ros lidar.launch.py [serial_port:=/dev/serial/by-id/...]` → `/scan` (`LaserScan`, frame `lidar_link`, ≈ 12.8 Hz measured).
- **Limits:** orientation and mounting pose not measured; no TF to `base_link`.

### Visualization
- **Launch:** `ros2 launch audi_car_ros visualization.launch.py rviz:=true` (robot_state_publisher + RViz2). Read-only.
- **RQT:** `rqt` with Topic Monitor / Plot / Message Publisher; `ros2 topic echo /vehicle_actuation/state`.

## Launch files

| File | Starts | Arguments |
|---|---|---|
| `actuation.launch.py` | `actuation_node` | `config`, `serial_port` |
| `sensors.launch.py` | `ultrasonic_node`, `ego_motion_node`, `battery_node` | `config`, `enabled` |
| `vehicle.launch.py` | actuation + sensors | `serial_port`, `sensors` |
| `lidar.launch.py` | `rplidar_ros` driver | `serial_port` |
| `visualization.launch.py` | `robot_state_publisher`, optional RViz2 | `rviz`, `rviz_config` |

Cameras: not on this branch yet (see `CONTINUATION.md`).
