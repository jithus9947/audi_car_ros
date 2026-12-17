# Audi ROS Control (Android)

Native Kotlin/Jetpack Compose application for authenticated SSH forwarding to a
Jetson-local Audi dashboard. It is isolated from the ROS workspace and has no ROS 2
or Arduino dependency.

## Safety

- The app never trusts an SSH host key automatically: paste a full OpenSSH
  `known_hosts` entry verified independently.
- Motion controls fail closed until the Jetson dashboard exposes the exclusive-owner
  lease described in `INTEGRATION_HANDOVER.md`.
- Emergency stop is a request to the existing Jetson controller, not an independent
  physical cutoff or physical-stop acknowledgement.
- Propulsion must remain disabled during Android application development.

## Build

```bash
export ANDROID_HOME="$HOME/Android/Sdk"
cd /home/ros/audi_car/audi_car_ros/android_app
./gradlew assembleDebug
```

The debug APK is `app/build/outputs/apk/debug/app-debug.apk`.
