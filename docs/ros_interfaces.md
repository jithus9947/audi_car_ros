# ROS 2 interface reference

All names are on the Jetson; `ros_link.py` mirrors the ones marked **L** to the laptop (→ = laptop to Jetson).

## Actuator: `/vehicle_actuation` (`actuation_node`)

### Command inputs (priority 1 = highest)

| Pri. | Topic | Type | Content | L |
|---|---|---|---|---|
| 1 | `~/teleop_command_percent` | `geometry_msgs/Vector3Stamped` | x throttle %, y steering % (+right); from `teleop_node` | |
| 2 | `~/manual_percent` | `geometry_msgs/Vector3` | x throttle %, y steering % (+right) | → |
| 3 | `~/command_percent` | `geometry_msgs/Vector3Stamped` | dashboard / Android | |
| 4 | `/ackermann_cmd` | `ackermann_msgs/AckermannDrive` | `speed` m/s (+forward), `steering_angle` rad (+left) | → |
| 5 | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` m/s, `angular.z` rad/s; δ = atan(L·ω/v), L = 0.360 m | → |

Percent inputs: throttle within ±`throttle_limit`, steering ±100 (normalised to the raw endpoints);
out-of-range messages are ignored with a warning. Stamped inputs older than 250 ms are ignored.
Publish at ≥ 10 Hz; a source expires 250 ms after its last message.

### Other inputs

| Name | Type | Effect | L |
|---|---|---|---|
| `~/emergency_stop` | `std_msgs/Bool` (true) | neutral + firmware e-stop, latched | → |
| `~/stop` | `std_srvs/Trigger` | same as above | → |
| `~/light_mask` | `std_msgs/UInt8` | head 1, brake 4, left 8, right 16, reverse 32, hazard 24 | → |

### Outputs

| Topic | Type | Content | L |
|---|---|---|---|
| `~/state` | `std_msgs/String`, latched | `starting`, `ready`, `stopped` | ✓ |
| `~/diagnostics` | `diagnostic_msgs/DiagnosticArray`, 5 Hz | active source, held sources, outputs, steering estimate, firmware, stop reason | ✓ |
| `~/light_state` | `std_msgs/UInt8`, latched | applied light mask | ✓ |
| `~/light_result` | `std_msgs/String`, latched | `OK: …` / `REJECTED: …` | ✓ |

### Parameters (`config/actuation.yaml`, read-only at runtime)

| Parameter | Value | Meaning |
|---|---|---|
| `serial_port` | per vehicle | persistent role-4 path |
| `command_timeout` | 0.25 s | source expiry (≤ 0.5 enforced) |
| `throttle_locked` | true (package) | zero throttle for every source |
| `throttle_limit` | 15.0 % | highest measured throttle |
| `steering_raw_left/right` | −80 / +80 % | verified endpoints |
| `wheelbase_m` | 0.360 | for `/cmd_vel` |
| `steering_{left,right}_angle_rad` / `_percent` | table | measured steering, from 0 |
| `{forward,reverse}_speed_mps` / `_throttle_percent` | table | measured speed, from 0 |
| `control_rate_hz` | 40 | output rate (20–100) |
| `startup_neutral` | 10 s | neutral before ready (≥ 10) |
| `expected_version` | 5 | firmware version check |
| `raw_tx_logging` | false | log throttle/e-stop writes |

## Sensors (all disabled by default; enabled by the generated Jetson config)

| Node | Topic | Type | L |
|---|---|---|---|
| `ultrasonic_node` | `/ultrasonic/{rear_center,rear_center_left,rear_center_right,side_left,side_right}` (fitted board) | `sensor_msgs/Range` (m) | ✓ |
| `ego_motion_node` | `/imu/data_raw` | `sensor_msgs/Imu` (no orientation) | ✓ |
| | `/wheel/{left,right}_tach` / `_direction` / `_timestamp_us` | `Int32` / `Int8` / `UInt32` | ✓ |
| | `/wheel/{left,right}_speed_mps`, `/vehicle/measured_speed_mps` | `Float32` (m/s, +forward) | ✓ |
| | `/ego_motion_node/diagnostics` | `DiagnosticArray` | ✓ |
| `battery_node` | `/battery/sensors_voltage`, `/battery/sensors_cell{1..6}_voltage` | `Float32` (V) | ✓ |
| | `/battery/state` | `sensor_msgs/BatteryState` | ✓ |
| RPLIDAR driver | `/scan` | `sensor_msgs/LaserScan`, frame `lidar_link`, ≈12.8 Hz | separate stream |

Only the rear/side ultrasonic board (role 5) is fitted. Vehicle speed is published only when both wheels
are fresh and agree in direction.

## Teleop: `teleop_node`

Publishes `/vehicle_actuation/teleop_command_percent` and `/vehicle_actuation/emergency_stop`; reads key
states from the terminal, or from a FIFO (`key_state_fifo`) written by the optional laptop key window `key_window.py`. Ramps: throttle 10 %/s, steering
40 %/s; deadman 180 ms per axis.
