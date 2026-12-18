# audi_car_ros

Unified ROS 2 Jazzy package for the legacy Audi AADC vehicle. It has one simple role-4 actuator node and explicit, role-gated support for legacy sensor boards. The original AADC source, original manuals, and Arduino firmware remain unchanged; prior workspaces are historical only.

## Confirmed status and Arduino roles

| Board/node | Status | AADC role |
|---|---|---|
| `actuation_node` | physically tested, firmware 5 | **4** `CENTER_ACTUATORS` |
| other centre board | board ID confirmed, firmware 5; function/cabling unverified | **3** `CENTER_MEASUREMENT` |
| `ultrasonic_node` | protocol migrated; physical board not identified | unset: legacy IDs may be **1** `FRONT_US` or **5** `REAR_US` |
| `ego_motion_node` | protocol migrated; physical board not identified | candidate **6** `REAR_IMU_WHEELENC` |
| remaining board | unverified | may be **2** `FRONT_IMU` or **7** `TOP_RIGHT_OF_WAY` |

Only role 4 is an actuator board. Sensor nodes are disabled by default, require one explicit persistent serial path and expected-role handshake, and reject role 4. No discovery or port scan occurs.

## Recovered technical parameters

| Parameter | Value/status | Evidence |
|---|---:|---|
| Wheel circumference | 0.328 m effective | roll-out 2026-12-16 (AADC default 0.34 m) |
| Encoder scale | 60 counts/revolution | AADC converter and Hardware Description PDF p.16: 30 slots, both edges |
| Timestamp unit | microseconds | AADC wheel-speed formula |
| Wheelbase / front track | 0.360 m / 0.265 m | measured 2026-12-16 |
| Steering servo travel | 60° servo specification, not confirmed road-wheel range | Hardware Description PDF p.17 |
| ESC condition | neutral/zero required at startup; speed and steering potentiometers fitted | Hardware Description PDF p.32 |
| Legacy speed PID defaults | Kp 10, Ki 0.85, Kd 0.01; **not enabled** | `WheelSpeedController.h` |

The external `FHW-AutonomousDriving/ros_adas2019` reference was reviewed at branch `ros2`, commit `be230998d03ddde4374f186a1cc80992905cfed0` (GPL-3.0). It is technical reference only; no GPL source was copied into this BSD-4-Clause package.

## Build and launch

```bash
source /opt/ros/jazzy/setup.bash
cd ~/audi_car/audi_car_ros
colcon build --packages-select audi_car_ros --symlink-install
source install/setup.bash
ros2 launch audi_car_ros vehicle.launch.py
```

Use the `audi-*` commands below on the real vehicle; they add the port, duplicate and readiness checks.

## Actuator node

`actuation_node` (`/vehicle_actuation`) owns the role-4 Arduino. It identifies the board, holds neutral
for 10 s, then is ready by itself. There is no arming step: **a command acts immediately.**

| Priority | Topic | Type | Meaning |
|---|---|---|---|
| 1 | `/vehicle_actuation/teleop_command_percent` | `Vector3Stamped` | keyboard; has control while `audi-drive` is open |
| 2 | `/vehicle_actuation/manual_percent` | `geometry_msgs/Vector3` | RQT: x throttle %, y steering % (+right) |
| 3 | `/vehicle_actuation/command_percent` | `Vector3Stamped` | browser dashboard and Android |
| 4 | `/ackermann_cmd` | `ackermann_msgs/AckermannDrive` | **primary**: speed m/s, steering_angle rad (+left) |
| 5 | `/cmd_vel` | `geometry_msgs/Twist` | linear.x m/s, angular.z rad/s (wheelbase 0.360 m) |

The highest-priority source with a command younger than 250 ms is used; otherwise the output is neutral.
Publish at 10 Hz or faster. A source that kept
commanding motion while overridden does not resume when the higher one ends: the output is neutral until it
pauses for 250 ms or sends neutral.

- `/vehicle_actuation/state` (latched): `starting`, `ready` or `stopped`. Details are in `/vehicle_actuation/diagnostics`.
- `/vehicle_actuation/emergency_stop` (`Bool` true) or the `/vehicle_actuation/stop` service: neutral plus
  firmware stop, latched until the node restarts. A lost or wrong board stops the node the same way.
- `/vehicle_actuation/light_mask` (`UInt8`), acknowledged on `light_state` and `light_result`.
- `throttle_locked: true` in `config/actuation.yaml` forces zero throttle for **every** source, keyboard included;
  steering still works. The vehicle's own config has it unlocked since 2026-12-17: switch cutoff, key release,
  e-stop, command timeout and lost connection all stopped the wheels (in the air, 10 %).
- **The neutral potentiometer can run the motor while neutral is being sent.** After handling the car, check with the
  wheels raised that they stay still; only the propulsion switch stops this fault.
- Steering angles use the measured table (raw ±40 %, about +0.276 / −0.222 rad) and are limited there, never
  extrapolated. Percent commands reach the verified endpoints (raw ±80 %).
- Speed commands (m/s) use separate measured forward and reverse tables, limited to **+0.75 / −0.53 m/s** (15 %):

  | Throttle | Forward | Reverse |
  |---|---|---|
  | 9 % | 0.19 m/s | – |
  | 10 % (11 % is the same byte) | 0.33 m/s | – |
  | 12 % | 0.40 m/s (provisional) | 0.22 m/s |
  | 15 % | 0.75 m/s | 0.53 m/s |

  Open loop: 15 % forward gave 0.63–0.77 m/s, and a 0.55 m/s ROS command gave about 0.61 m/s (2.22 m in 4 s).
  Values in between are interpolated, not measured; below the lowest measured speed the car may not move. There is no acceleration ramp. 20 % is unmeasured and stays locked.
- A source that times out (250 ms) with throttle applied stays at neutral until it sends neutral (keyboard: release
  the key; ROS: speed 0 **and** steering 0), so throttle never jumps back after a dropout. This also applies when a
  speed publisher was stopped with Ctrl-C: send one zero command before the next nonzero one.
  A driving program should stream zero first, then the speed; `speed_command.py SPEED SECONDS` (laptop) does that.
  Verified at command level on the car 2026-12-17 (TX bytes stayed 90 until release); the motor did not run in
  that test, so physical dropout verification is still pending.

## Sensor outputs and measured speed

- Ultrasonic: `/ultrasonic/<position>` (`sensor_msgs/msg/Range`), legacy centimetres converted to metres.
- IMU: `/imu/data_raw` (`sensor_msgs/msg/Imu`), acceleration g→m/s², gyro deg/s→rad/s; no orientation is invented.
- Raw wheel values: `/wheel/{left,right}_tach`, `/wheel/{left,right}_direction`.
- Optional encoder feedback: `/wheel/{left,right}_speed_mps`, `/vehicle/measured_speed_mps`, `/ego_motion_node/diagnostics`.
- Battery: 6S system pack only (`/battery/sensors*_voltage`, `/battery/state`). The 2S actuator pack is wired directly to
  the ESC, so it is unavailable here and monitored with an external battery checker.

Calibrated 2026-12-16: 60 counts/revolution, 0.328 m effective circumference, 5.464 mm/count, direction flag 0 = forward (steered wheels leading).
Speed uses a 0.25 s window and is enabled in the Jetson sensor config. The sign was confirmed by a two-way push test on 2026-12-17 (the earlier flag 1 was wrong).

## Safe request-only identification of the three remaining boards

Disconnect/stop any node owning the candidate board first. Supply **one known persistent path at a time**, never a `ttyACM*` name. This command opens only that specified port, waits 2 seconds, transmits only request frames, logs raw TX/RX, prints the returned role/version, and closes it. `expected_role:=0` means inventory-only: accept any valid role 1–7.

```bash
source /opt/ros/jazzy/setup.bash
source ~/audi_car/audi_car_ros/install/setup.bash
CANDIDATE=/dev/serial/by-path/<one-unverified-board>
ros2 run audi_car_ros identification_node --ros-args \
  -p hardware:=serial -p serial_port:="$CANDIDATE" -p expected_role:=0 \
  -p dtr:=true -p rts:=true -p boot_wait:=2.0 -p timeout_sec:=5.0 \
  -p raw_hex_logging:=true
```

Run the same bounded command separately for remaining board 1, board 2, and board 3, recording each physical cable/label, persistent path, role, and firmware. Do not launch a sensor node until its path and role are confirmed. Do not run it while the role-4 actuation node owns its port.

## Remaining physical work

1. Measure 20 % forward and reverse with at least 6 m of clear floor, then extend the tables and `throttle_limit`.
2. Physically verify the neutral hold after a command dropout (command level is verified).

## Jetson deployment

Transfer source only—never `build/`, `install/`, `log/`, caches, or x86 binaries—then build natively after verifying ROS/Ubuntu compatibility, `dialout` access, persistent paths, and role IDs.

## Laptop shortcuts and native RQT

`audi_shell.sh` (sourced from `~/.bashrc`) provides on the laptop: `audi-start`, `audi-controller` (starts the actuator node
on the Jetson; it keeps running after SSH closes), `audi-controller-stop` (controller only, neutral),
`audi-drive`, `audi-dashboard`, `audi-status` (SSH/link + Jetson status), `audi-stop`, `audi-sync`,
`audi-build`, `audi-topics`, `audi-nodes`, and native RQT: `audi-rqt`, `audi-publisher`,
`audi-service`, `audi-plot [ultrasonic|imu-accel|imu-gyro|wheels|direction|timestamps|battery|speed]`,
`audi-monitor` (diagnostics; needs `ros-jazzy-rqt-runtime-monitor`), `audi-link [start|status|stop]`, and
the fallback `audi-rqt-remote [publisher|service|plot GROUP]` (Jetson RQT over SSH X11).

### LiDAR (RPLIDAR A2M8)

`audi-lidar-start` starts the driver on the Jetson and, on the laptop, the `/scan` stream; `audi-lidar-view` opens RViz2;
`audi-lidar-stop` stops the motor, driver and stream; `audi-lidar-status` shows the state. This is independent of the vehicle
nodes: `audi-stop` does not stop the LiDAR. The driver is the official `ros-foxy-rplidar-ros` 2.0.2 package, unpacked without sudo
in `~/audi_car/drivers/rplidar` on the Jetson (repeat with `apt-get download` and `dpkg -x`). The data uses its own SSH session
(`lidar_stream.py`), not `ros_link.py`. Interface: `PERCEPTION_ANDROID_HANDOVER.md`.

### Daily start (laptop)

```bash
audi-start          # sensors + dashboard on the Jetson
audi-controller     # actuator node, waits until ready
audi-link start     # laptop ROS 2 <-> Jetson, keeps running and reconnects by itself
```

Then use plain `ros2` commands or RQT in any laptop terminal. Stop with `audi-link stop` and `audi-stop`.

`ros_link.py` mirrors all sensor, state and diagnostic topics under the original node names and forwards
`/ackermann_cmd`, `/cmd_vel`, `/vehicle_actuation/manual_percent`, `light_mask`, `emergency_stop` and the
`stop` service. Other Jetson services and parameters are not mirrored; use `ssh audi-jetson` for those.
It runs over one SSH session with key authentication. Native Foxy-Jazzy DDS is not used: without SROS2 anyone
on the Wi-Fi could steer the car. Motion samples more than 150 ms late are dropped. After a lost connection or
a stall over 0.6 s a motion publisher must pause for 0.5 s (stop and start it) before it can drive again.

## Project organization and handover

The active ROS workspace is self-contained. Consolidated technical references are in `docs/legacy_analysis`, the external GPL-3.0 reference repository is in `references/ros_adas2019` and is protected by `references/COLCON_IGNORE`, and historical commissioning records are in `checkpoints/phase1-20261209`. See `SKILL_REPORT.md` for the verified handover, safety state, integration procedure, and deployment instructions. Archived workspaces and backups are optional historical evidence only and are not required to build or run this workspace.

## Portable installation and deployment

The active workspace has no runtime, build, or installation dependency on `junks`, archived workspaces, old virtual environments, ZIP files, or temporary build directories. Python dependency: `pyserial>=3.5,<4` (`python3-serial` is preferred). ROS/system dependencies are declared in `src/audi_car_ros/package.xml` and installed through apt/rosdep; do not install `rclpy` or ROS messages with pip.

On the validated platform (**Ubuntu 24.04 + ROS 2 Jazzy**, x86_64), run:

```bash
cd /path/to/audi_car_ros
bash install.sh
source setup_env.sh
bash check_system.sh
```

`install.sh` detects OS, architecture, Jetson markers, ROS package availability, colcon, rosdep, PySerial, and `dialout`; it builds natively but never opens serial hardware or launches/arms the vehicle. It stops rather than forcing an unvalidated operating system or ROS distribution. Jetson AGX Xavier is **not yet validated**: confirm its JetPack/Ubuntu/ROS first. Native deployment requires a compatible Ubuntu 24.04 + ROS Jazzy image, or a tested compatible container; do not upgrade/flash JetPack from this project.

### Source-only Jetson transfer

Transfer source/resources only, not laptop build artifacts, virtual environments, logs, or archives:

```bash
ssh jetson 'mkdir -p ~/audi_car/src'
rsync -a --delete \
  --exclude build --exclude install --exclude log --exclude __pycache__ \
  --exclude '*.pyc' --exclude '.pytest_cache' \
  /path/to/audi_car_ros/ jetson:~/audi_car/audi_car_ros/
rsync -a /path/to/src/AADC/ jetson:~/audi_car/src/AADC/
rsync -a /path/to/src/doc/ jetson:~/audi_car/src/doc/
ssh jetson 'cd ~/audi_car/audi_car_ros && bash install.sh'
```

After native installation on the target:

```bash
cd ~/audi_car/audi_car_ros
source setup_env.sh
bash check_system.sh
ros2 launch audi_car_ros vehicle.launch.py
```

Re-identify all Arduino boards on the target with explicit persistent `/dev/serial/by-path/...` paths. Never transfer laptop `ttyACM*` assumptions or use serial mode without separate physical approval.

## Optional camera, TF, and RViz2 visualization

`visualization.launch.py` is non-actuating: it starts only `robot_state_publisher` and, when requested, RViz2. It never opens a serial device, launches an actuator or sensor node, arms the controller, or publishes a command.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/audi_car/audi_car_ros
source install/setup.bash
ros2 launch audi_car_ros visualization.launch.py rviz:=true
```

The static description is installed as `description/audi_aadc.urdf`; its TF root is `base_link`, with front/rear axle, four wheel, front-camera, IMU, LiDAR, and ultrasonic frame placeholders. The 0.370 m axle separation is an original AADC software default, not a survey. Five rear/side ultrasonic poses and the LiDAR pose are reference-only values from `references/ros_adas2019/ros_adas2019/launch`; all camera/IMU and remaining sensor poses, wheel track, wheel diameter, steering geometry, and vehicle body geometry require physical measurement. No odometry is published or displayed as validated data.

