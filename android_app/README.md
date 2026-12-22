# Audi ROS Control (Android)

Native Kotlin/Jetpack Compose application for authenticated SSH forwarding to a
Jetson-local Audi dashboard. It is isolated from the ROS workspace and has no ROS 2
or Arduino dependency.

## Safety

- The app never trusts an SSH host key automatically: paste a full OpenSSH
  `known_hosts` entry verified independently.
- Motion controls are enabled only while the Jetson actuator reports `ready`; the API is
  described in `../docs/ros_interfaces.md` (Dashboard HTTP API) (the former owner-lease API was removed on
  2026-12-17).
- Emergency stop is a request to the existing Jetson controller, not an independent
  physical cutoff or physical-stop acknowledgement.
- Test new app versions with the wheels raised and a hand at the propulsion switch.

## Build

```bash
export ANDROID_HOME="$HOME/Android/Sdk"
cd audi_car_ros/android_app   # JDK 17 or newer (built with OpenJDK 21)
./gradlew assembleDebug
```

The debug APK is `app/build/outputs/apk/debug/app-debug.apk`.
