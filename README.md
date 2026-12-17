# audi_car_ros

Unified ROS 2 Jazzy package for the legacy Audi AADC vehicle. It retains the physically tested role-4 actuator controller and has explicit, role-gated support for legacy sensor boards. The original AADC source, original manuals, and Arduino firmware remain unchanged; prior workspaces are historical only.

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
| Wheel circumference | 0.34 m (documented software default) | `src/AADC/.../ConverterWheels/ConverterWheels.{h,cpp}` |
| Encoder scale | 60 counts/revolution | AADC converter and Hardware Description PDF p.16: 30 slots, both edges |
| Timestamp unit | microseconds | AADC wheel-speed formula |
| Wheelbase | 0.370 m (original software default, not measured) | `UltrasonicACC.h` |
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

`vehicle.launch.py` is safe by default: mock actuation, sensor links disabled, and no automatic arm. Serial actuation requires separate physical approval, the verified persistent role-4 path, and a single serial owner.

## Interfaces and safety

- `/ackermann_cmd` — `ackermann_msgs/msg/AckermannDrive`, primary interface.
- `/cmd_vel` — `geometry_msgs/msg/Twist`, compatibility interface.
- `/vehicle_actuation/manual_percent` — `geometry_msgs/msg/Vector3`, guarded calibration only.
- `/vehicle_actuation/command_percent` — stamped direct calibration command.
- `/vehicle_actuation/teleop_command_percent` — stamped keyboard command; keyboard takes ownership from dashboard neutral traffic.
- `/vehicle_actuation/arm`, `/vehicle_actuation/stop`, `/vehicle_actuation/reset_fault`.

Role 4 uses 115200 8N1 with DTR/RTS asserted, board/version verification, startup neutral, explicit arm from fresh neutral, watchdog trigger `1`, timeout neutral, latched stop/e-stop, and recoverable-fault reset. The evidenced emergency-stop/watchdog trigger is `1`; never send `0`.

Keyboard arming/steering, role-4 communication, stationary Ackermann steering, and reset-fault were previously physically exercised. The keyboard throttle step is now 5% because the former 1% forward command quantized to neutral; steering retains its prior 1% step. This software correction has not been physically retested. Keyboard input is capped at ±20%, and dashboard throttle remains locked. The previous post-shutdown motor-stop failure remains a physical safety blocker until PWM/ESC stopping is measured and verified. `longitudinal_speed_enabled` remains false: nonzero `/ackermann_cmd` and `/cmd_vel` speed must stay gated until physical stop verification and independently measured forward/reverse throttle-to-speed calibration are complete.

For a single foreground keyboard session, run `./start_keyboard.sh`. It reuses one healthy role-4 controller or starts one, refuses duplicate/faulted nodes and serial owners, then runs the interactive teleop in the terminal. It leaves sensor nodes and the dashboard untouched. `E` arms, `W/S` command forward/reverse, `A/D` steer, `Space` returns both axes to neutral, and `Q` latches the emergency stop. The script keeps the current ±20% limits, 5% throttle steps, and 1% steering steps; changing limits requires separate physical verification and approval.

## Sensor outputs and measured speed

- Ultrasonic: `/ultrasonic/<position>` (`sensor_msgs/msg/Range`), legacy centimetres converted to metres.
- IMU: `/imu/data_raw` (`sensor_msgs/msg/Imu`), acceleration g→m/s², gyro deg/s→rad/s; no orientation is invented.
- Raw wheel values: `/wheel/{left,right}_tach`, `/wheel/{left,right}_direction`.
- Optional encoder feedback: `/wheel/{left,right}_speed_mps`, `/vehicle/measured_speed_mps`, `/ego_motion_node/diagnostics`.
- Battery: `/battery/*_voltage` and observed pack samples only; no fabricated state of charge.

Encoder speed is disabled in `config/sensors.yaml`. When explicitly enabled after role-6 identification, it uses the documented 0.34 m circumference, 60 counts/revolution, unsigned 32-bit wrap-safe tick/timestamp deltas, microsecond timestamps, and optional first-order filtering (`alpha=0.3`). Vehicle speed publishes only when both wheel samples are fresh and their reported directions agree (`0` forward, `1` reverse). Those values remain documented defaults until verified on the fitted board; this node does not publish odometry.

On 2026-12-15, repeated manually marked revolution tests produced forward deltas of `+81/+78` and `+79/+98`, and reverse deltas of `+105/+78` and `+98/+101` (left/right). Direction fields varied within every capture. One stationary capture held counts for 21.48 s, but the repeated stationary capture advanced both counters by `+6` over 21.00 s. Therefore neither the 60-count reference, stationary count semantics, nor the forward/reverse flag convention is validated on this fitted board, and `encoder_speed_enabled` must remain false.

Role-4 light masks head, brake, reverse, left, right, hazard, and off were physically confirmed with propulsion isolated. Lights are non-motion: the controller accepts any combination of the verified bits (head `0x01`, brake `0x04`, left `0x08`, right `0x10`, reverse `0x20`) on `/vehicle_actuation/light_mask` while DISARMED or ARMED (no arming needed), never during startup or FAULT, and acknowledges on the latched topics `/vehicle_actuation/light_state` and `/vehicle_actuation/light_result`. The dashboard light buttons toggle bits and show the acknowledged mask. Steering is visually centred at `0%`; `+20%` moves right and `-20%` moves left, both returning to straight. The active `steering_limit` is conservatively `20%`, the only physically verified command envelope. Road-wheel angle mapping is unmeasured and must not be inferred.

**2026-12-15 transfer status:** `audi_car_ros` builds on the current Ubuntu 24.04 / ROS 2 Jazzy x86_64 host and `check_system.sh` passes without opening a serial device. The workspace is portable, but Jetson support is not claimed until its Ubuntu release, architecture, JetPack, and ROS installation are checked by `install.sh` on that machine. Re-identify and explicitly configure every persistent serial path after transfer. Keep `hardware:=mock`, sensor nodes disabled, `longitudinal_speed_enabled:=false`, and nonzero standard speed commands blocked until the corresponding physical gates are cleared.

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

1. Request-only identify the three remaining boards and map each physical cable/path.
2. For the role-6 candidate, verify tach count semantics, timestamp progression/wrap, direction convention, and both-wheel agreement before enabling encoder speed.
3. Measure wheelbase, road-wheel steering range/centre, and independent forward/reverse throttle-to-speed points before enabling standard speed commands.
4. With propulsion isolated, measure the Arduino and ESC PWM at neutral, timeout, disarm, stop/e-stop, serial shutdown, and reset. Resolve the physical stopping issue before powered operation through standard speed interfaces.

## Jetson deployment

Transfer source only—never `build/`, `install/`, `log/`, caches, or x86 binaries—then build natively after verifying ROS/Ubuntu compatibility, `dialout` access, persistent paths, and role IDs.

## Laptop shortcuts and native RQT

`audi_shell.sh` (sourced from `~/.bashrc`) provides on the laptop: `audi-start`, `audi-controller` (starts the controller
DISARMED on the Jetson; it keeps running after SSH closes), `audi-controller-stop` (controller only, neutral),
`audi-drive`, `audi-dashboard`, `audi-status` (SSH/link + Jetson status), `audi-stop`, `audi-sync`,
`audi-build`, `audi-topics`, `audi-nodes`, and native RQT: `audi-rqt`, `audi-publisher`,
`audi-service`, `audi-plot [ultrasonic|imu-accel|imu-gyro|wheels|direction|timestamps|battery|speed]`,
`audi-monitor` (diagnostics; needs `ros-jazzy-rqt-runtime-monitor`), `audi-link [status|stop]`, and
the fallback `audi-rqt-remote [publisher|service|plot GROUP]` (Jetson RQT over SSH X11).

Native RQT runs on the laptop (Jazzy) against the Jetson (Foxy) through `ros_link.py`. Both ROS
graphs remain localhost-only; the link is one SSH session (key auth) whose stdin/stdout carries
allow-listed messages as field-wise JSON, which avoids Foxy/Jazzy DDS and type-hash differences.
The first RQT window starts it; it closes ~3 s after the last one exits. Sensors, IMU, wheels,
battery, controller state, light acknowledgement, diagnostics and `/rosout` are mirrored read-only
(coalesced to the latest sample, ≤50 Hz per topic). RQT Graph shows the mirror node `jetson_link`;
`audi-nodes` and `/audi_link/status` list the real Jetson nodes. Upstream, enforced on the Jetson:
light mask, e-stop (true only) and the stop service always; `manual_percent` plus arm/reset_fault
only with `AUDI_CAR_RQT_ACTUATION=steering` (throttle must be 0) or `=full`, after typing
`SUPERVISED`: commissioning only, until physical stopping verification is complete. Heartbeats run
at 10 Hz both ways; after 0.6 s of silence the Jetson publishes neutral, disarms if the link armed,
logs to `~/audi_car/run/ros_link.log` and exits (no reconnect or resume); motion samples delivered
>150 ms late are discarded, and the controller's 250 ms command timeout still applies.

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

