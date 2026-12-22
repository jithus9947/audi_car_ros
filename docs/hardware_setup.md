# Hardware configuration

Do these steps once per vehicle (and again after rewiring USB). Propulsion switch **off** throughout.

## 1. Serial access

The Jetson user must be in the `dialout` group (administrator task). Check: `id -nG | grep -w dialout`.

## 2. Identify the Arduino boards (request-only)

Helper on the vehicle computer: `./jetson_vehicle.sh identify`. With no vehicle nodes running,
it opens each `/dev/serial/by-path/*` device in turn, sends only info-request frames (no actuator frames),
and prints the role and firmware of every board. It then writes, next to the workspace on the Jetson:

| File | Content |
|---|---|
| `jetson_hardware.env` | persistent path of roles 3, 4, 5, 6 |
| `actuation_jetson.yaml` | copy of `config/actuation.yaml` with the role-4 path |
| `sensors_jetson.yaml` | copy of `config/sensors.yaml` with the sensor paths, identified sensors enabled |

It stops if role 4 is missing or a role is found twice. Expected: roles 3, 4, 5, 6, firmware 5.

Manual identification of a single board:

```bash
ros2 run audi_car_ros identification_node --ros-args -p hardware:=serial \
  -p serial_port:=/dev/serial/by-path/<board> -p expected_role:=0 -p dtr:=true -p rts:=true \
  -p boot_wait:=2.0 -p timeout_sec:=5.0 -p raw_hex_logging:=true
```

Never use `ttyACM*` names: they change between boots. Never run identification on a port the actuator
node owns.

## 3. Calibration after identification, and the throttle lock

`identify` restores every validated calibration value automatically: the generated files are copies of the
committed `config/actuation.yaml` (steering endpoints and tables, speed tables, `throttle_limit` 15 %) and
`config/sensors.yaml` (encoder circumference, counts/rev, direction), with **only** the serial paths
replaced (sensor nodes are also enabled). Check after each run:

```bash
diff <(grep -v serial_port src/audi_car_ros/config/actuation.yaml) \
     <(grep -v serial_port ../actuation_jetson.yaml)   # on the Jetson: no output expected
```

The throttle is **locked** in every generated file (`throttle_locked: true`). No script, installer or
deployment step unlocks it. Unlocking is a deliberate operator action, done only after the stop check in
[safety_and_operation.md](safety_and_operation.md) (rule 2) on this vehicle and with a hand at the
propulsion switch:

```bash
# on the Jetson, controller stopped
sed -i 's/^    throttle_locked: true/    throttle_locked: false/' ~/audi_car/actuation_jetson.yaml
```

The new value applies at the next actuator start; `/vehicle_actuation/diagnostics` (`throttle_locked`) and `/api/status` report it.
Re-running `identify` regenerates the file and locks the throttle again; this is intentional.

## 4. Steering and speed calibration

`config/actuation.yaml` holds the values measured on this car (raw steering endpoints ±80 %, steering
angle table, forward/reverse speed tables up to 15 %). Another vehicle needs its own measurement; the
method is described in the documentation repository, section 6. Never copy tables between vehicles.

## 5. Encoder parameters

`config/sensors.yaml`, `ego_motion_node`: `wheel_circumference_m: 0.328`, `tach_counts_per_revolution: 60`,
`forward_direction_value: 0`, `encoder_speed_enabled: true`. Measured on this car only.

## 6. LiDAR

The RPLIDAR A2M8 appears as a CP2102 USB serial adapter; `launch/lidar.launch.py` uses its
`/dev/serial/by-id/usb-Silicon_Labs_CP2102_...` name (or pass `serial_port:=`). Orientation and mounting pose are not measured.

## 7. Network

Nothing listens on the network: ROS discovery is localhost-only (`scripts/setup_env.sh` or the exports in the README) and the dashboard binds to
`127.0.0.1`. All access is through SSH with keys. Do not set `AUDI_CAR_ROS_NETWORK=1` on the vehicle.
