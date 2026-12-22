# Installation and first start

Standard ROS 2 workflow: system packages → colcon build → configure the hardware → `ros2 run` / `ros2 launch`.
Nothing here opens a serial port or moves the car until you start a hardware node yourself.

| Branch | OS | ROS 2 | Python | Typical computer |
|---|---|---|---|---|
| `jazzy` (default) | Ubuntu 24.04 | Jazzy | 3.12 | development laptop |
| `foxy` | Ubuntu 20.04 (JetPack 5.1.3) | Foxy | 3.8 | Jetson AGX Xavier on the car |

Foxy is end-of-life (since 2023-06) and receives no updates; it is kept only because JetPack 5 on the Jetson
AGX Xavier ships Ubuntu 20.04. Both branches have the same nodes, topics, parameters, calibration and safety
behaviour. This repository does not need the original AADC material.

## 1. Prerequisites

Install ROS 2 from the official instructions (Jazzy: <https://docs.ros.org/en/jazzy/Installation.html>,
Foxy: <https://docs.ros.org/en/foxy/Installation.html>), then (replace `jazzy` with `foxy` on 20.04):

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-ackermann-msgs ros-jazzy-diagnostic-msgs \
  ros-jazzy-robot-state-publisher python3-serial python3-pytest python3-yaml
# colcon: python3-colcon-common-extensions (ROS apt) — any working colcon is sufficient
# optional: ros-jazzy-rviz2 ros-jazzy-rqt-common-plugins python3-tk (laptop key window)
# optional LiDAR: ros-jazzy-rplidar-ros  (without sudo: apt-get download + dpkg -x into $HOME)
sudo usermod -aG dialout "$USER"   # serial access to the Arduinos and the LiDAR; log in again
```

`rosdep install --from-paths src -y --ignore-src` installs the same packages where rosdep is set up.

## 2. Build

```bash
mkdir -p ~/audi_ws && cd ~/audi_ws
git clone -b jazzy <repository-url> audi_car_ros       # -b foxy on the Jetson
cd audi_car_ros
source /opt/ros/jazzy/setup.bash
colcon build --packages-select audi_car_ros --symlink-install
source install/setup.bash
colcon test --packages-select audi_car_ros && colcon test-result   # optional: 10 regression tests
```

Recommended environment for every terminal on the vehicle network (keeps ROS discovery on this computer):

```bash
export ROS_LOCALHOST_ONLY=1                       # Foxy
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST    # Jazzy
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS # avoids 0.3 s stalls (measured)
```

`setup_env.sh` sets all of this and sources ROS and the workspace; `install.sh` performs steps 1–2 with
checks and `check_system.sh` verifies the result without opening devices. They are optional helpers.

## 3. Configure the hardware

1. Identify each board (request-only; see [docs/hardware_setup.md](docs/hardware_setup.md)):
   `ros2 run audi_car_ros identification_node --ros-args -p hardware:=serial -p serial_port:=/dev/serial/by-path/<board> -p expected_role:=0 -p dtr:=true -p rts:=true`
2. Copy `src/audi_car_ros/config/actuation.yaml` and `sensors.yaml` to a directory outside the repository, enter the
   persistent paths, and set `enabled: true` for fitted sensors. All other values are the validated calibration of
   this car: do not change them for this vehicle.
3. Leave `throttle_locked: true` until the stop check in [docs/safety_and_operation.md](docs/safety_and_operation.md)
   is done, then change it deliberately in your copy.

## 4. Run

```bash
ros2 launch audi_car_ros vehicle.launch.py serial_port:=/dev/serial/by-path/<role-4> sensors:=true   # or:
ros2 launch audi_car_ros actuation.launch.py config:=$HOME/audi_config/actuation.yaml
ros2 launch audi_car_ros sensors.launch.py config:=$HOME/audi_config/sensors.yaml enabled:=true
ros2 run audi_car_ros teleop_node --ros-args -p throttle_limit:=15.0 -p steering_limit:=100.0   # own terminal
ros2 topic echo /vehicle_actuation/state
```

Every node is listed in [docs/nodes.md](docs/nodes.md).

## Android app (optional)

Gradle 8.11.1 with Android Gradle Plugin 8.7.3 needs a JDK 17 or newer to run; the app is compiled to Java 17
bytecode (`jvmTarget 17`). The last successful build used OpenJDK 21. Requires the Android SDK
(`ANDROID_HOME` or `sdk.dir` in an untracked `local.properties`):

```bash
cd android_app && ./gradlew assembleDebug   # app/build/outputs/apk/debug/app-debug.apk
```

## Remote operation over SSH (optional)

Laptop and Jetson are connected only through SSH with keys. `ros_link.py` mirrors topics between the two
computers over one SSH session (see README). Personal helper scripts for this are not required.
