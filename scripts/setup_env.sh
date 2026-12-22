#!/usr/bin/env bash
# Source this file: source /path/to/audi_car_ros/scripts/setup_env.sh
# It sources ROS Jazzy (laptop, Ubuntu 24.04) or Foxy (Jetson, Ubuntu 20.04) and this workspace.

_audi_car_ros_setup_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
_audi_car_ros_fail() {
  printf 'audi_car_ros setup: %s\n' "$*" >&2
  return 1 2>/dev/null || exit 1
}

_audi_car_ros_distro=""
for _d in jazzy foxy; do
  [[ -f "/opt/ros/$_d/setup.bash" ]] && { _audi_car_ros_distro="$_d"; break; }
done
if [[ -z "$_audi_car_ros_distro" ]]; then
  _audi_car_ros_fail 'Neither ROS 2 Jazzy nor Foxy is installed under /opt/ros. Install ROS 2 first (see README).'
  return 1 2>/dev/null || exit 1
fi
if [[ ! -f "$_audi_car_ros_setup_dir/install/setup.bash" ]]; then
  _audi_car_ros_fail "workspace is not built: $_audi_car_ros_setup_dir/install/setup.bash is missing. Run colcon build first (see README)."
  return 1 2>/dev/null || exit 1
fi

# ROS setup scripts are not nounset-safe on every distribution; preserve caller state.
_audi_car_ros_had_nounset=false
[[ $- == *u* ]] && _audi_car_ros_had_nounset=true
set +u
source "/opt/ros/$_audi_car_ros_distro/setup.bash"
source "$_audi_car_ros_setup_dir/install/setup.bash"
[[ $_audi_car_ros_had_nounset == true ]] && set -u
export AUDIO_CAR_ROS_WORKSPACE="$_audi_car_ros_setup_dir"
# Vehicle control must never be discoverable over shared Wi-Fi: commands reach the
# car only through SSH to the host that owns the Arduinos. Set AUDI_CAR_ROS_NETWORK=1 to opt out.
if [[ "${AUDI_CAR_ROS_NETWORK:-0}" != 1 ]]; then
  if [[ "$_audi_car_ros_distro" == foxy ]]; then
    export ROS_LOCALHOST_ONLY=1
  else
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  fi
fi
# Synchronous publishing (Jazzy default) can block about 0.33 s whenever another ROS program joins or
# leaves; that exceeds the 250 ms command timeout. Measured 2026-12-17: 0.34 s -> 0.05 s worst gap.
export RMW_FASTRTPS_PUBLICATION_MODE="${RMW_FASTRTPS_PUBLICATION_MODE:-ASYNCHRONOUS}"
printf 'audi_car_ros environment ready: ROS=%s workspace=%s\n' "${ROS_DISTRO:-unknown}" "$AUDIO_CAR_ROS_WORKSPACE"
unset _audi_car_ros_setup_dir _audi_car_ros_had_nounset _audi_car_ros_distro _d
unset -f _audi_car_ros_fail
