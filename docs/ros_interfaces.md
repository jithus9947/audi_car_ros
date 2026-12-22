# ROS 2 interface reference

All names are on the vehicle computer. Entries marked **L** are the ones usually monitored from a remote computer (→ = sent from there).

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
states from the terminal, or from a FIFO (`key_state_fifo`) written by an optional external key-state program. Ramps: throttle 10 %/s, steering
40 %/s; deadman 180 ms per axis.

## Dashboard HTTP API (`dashboard`, 127.0.0.1:8088)

Reached only through an SSH port forward (`ssh -N -L 8088:127.0.0.1:8088 <vehicle-host>`). Its own 200 ms deadman sends neutral.

| Request | Body | Effect |
|---|---|---|
| `GET /api/status` | – | all telemetry (actuator state, sensors, battery) |
| `POST /api/command` | `{"client":"android","throttle_percent":0,"steering_percent":0}` | always send **both** axes |
| `POST /api/neutral` | `{}` | both axes to zero |
| `POST /api/light` | `{"mask":int}` | head 1, brake 4, left 8, right 16, reverse 32 (hazard 24, off 0); any combination |
| `POST /api/estop` | `{}` | neutral + emergency stop, **latched until the actuator node is restarted** on the Jetson |


## Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| Wheels turn although neutral is sent | ESC neutral trim (potentiometer) disturbed | propulsion switch off; re-trim with wheels raised. No software fix |
| State stays `starting` / goes `stopped` with "no board info" | wrong port, board not powered, DTR/RTS off, another process owns the port | `ros2 topic echo /vehicle_actuation/diagnostics`; re-identify the boards; check USB hub power |
| `stopped: wrong board role N` | ports swapped after rewiring | re-identify the boards and update the serial paths (generated configs relock the throttle) |
| Steering works, throttle does not | `throttle_locked: true` | intended until stop paths are checked; see `docs/hardware_setup.md` §3 |
| Throttle stays 0 after a pause or Ctrl-C | neutral hold after a dropout | send one zero command (release keys; ROS: speed 0 and steering 0) |
| Warning "… held after a dropout or override" | a lower source kept sending while overridden | stop it or send neutral |
| `speed limited to the measured 0.75 m/s` | command above the table | expected; tables end at 15 % |
| `cmd_vel ignored: this car cannot turn at zero speed` | yaw rate with `linear.x = 0` | send a speed with the turn |
| Commands from the laptop arrive late or the car stops briefly | Wi-Fi delay > 150 ms or link stall > 0.6 s | expected safety behaviour; pause the publisher 0.5 s, check the network |
| 0.33 s stalls when a ROS program starts | synchronous FastDDS publishing | set `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS` (README) |
| Dashboard API answers 423 `locked` | throttle locked | send throttle 0 or unlock (above) |
| Dashboard API answers 409 `busy` | keyboard/RQT has priority or another client drives | release the other source |
| `/scan` missing or `no_data` | LiDAR USB dropout | stop and restart `lidar.launch.py` |
| Jetson disk full | `raw_tx_logging: true` left on | set it to false; delete old ROS logs in `~/.ros/log` |
