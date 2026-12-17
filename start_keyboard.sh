#!/usr/bin/env bash
# One-command keyboard driving: reuse a healthy role-4 controller or start one,
# then run teleop in THIS terminal. Limits stay at the verified ±20%.
# AUDI_CAR_CONTROLLER_ONLY=1: controller without teleop, tied to this terminal;
# with AUDI_CAR_CONTROLLER_DETACH=1 it keeps running until audi-controller-stop / audi-stop.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
# Per-host identified ports (Jetson) live outside the synced workspace.
HW_ENV="$ROOT/../jetson_hardware.env"
[[ -f "$HW_ENV" ]] && source "$HW_ENV"
if [[ "${AUDI_CAR_STEERING_ENDPOINT_CAL:-0}" == 1 ]]; then
  [[ "${AUDI_CAR_CONTROLLER_DETACH:-0}" != 1 ]] \
    || { printf 'The supervised endpoint test must stay tied to its terminal; refusing to detach.\n' >&2; exit 1; }
  # Supervised steering endpoint test: same config, raw range opened to +/-100 (normalized ==
  # raw); the controller then accepts only manual_percent with zero throttle.
  base="${AUDI_CAR_ACTUATION_CONFIG:?endpoint test needs the identified Jetson actuation config}"
  AUDI_CAR_ACTUATION_CONFIG="${base%.yaml}_endpoint.yaml"
  sed -e 's/^    steering_raw_left: .*/    steering_raw_left: -100.0/' \
      -e 's/^    steering_raw_right: .*/    steering_raw_right: 100.0/' \
      -e 's/^    steering_endpoint_calibration: .*/    steering_endpoint_calibration: true/' \
      "$base" >"$AUDI_CAR_ACTUATION_CONFIG"
  [[ "$(grep -c -E '^    steering_raw_(left|right): -?100.0$|^    steering_endpoint_calibration: true$' "$AUDI_CAR_ACTUATION_CONFIG")" == 3 ]] \
    || { printf 'Could not generate the endpoint-test config from %s.\n' "$base" >&2; exit 1; }
  printf 'STEERING ENDPOINT TEST controller: raw range +/-100 opened; steering helper only, throttle rejected.\n'
fi
SERIAL_PORT="${AUDI_CAR_ROLE4_PORT:-/dev/serial/by-path/pci-0000:00:14.0-usb-0:5.3.3:1.0}"
# Keyboard authority (%) and ramps (%/s). Above the physically verified 20% requires
# AUDI_CAR_ALLOW_UNVERIFIED_LIMITS=1 AND raising the controller limits in its config.
THROTTLE_LIMIT="${AUDI_CAR_THROTTLE_LIMIT:-${AUDIO_CAR_THROTTLE_LIMIT:-20.0}}"
STEERING_LIMIT="${AUDI_CAR_STEERING_LIMIT:-${AUDIO_CAR_STEERING_LIMIT:-100.0}}"  # normalized
THROTTLE_STEP="${AUDI_CAR_THROTTLE_STEP:-${AUDIO_CAR_THROTTLE_STEP:-1.0}}"
STEERING_STEP="${AUDI_CAR_STEERING_STEP:-${AUDIO_CAR_STEERING_STEP:-1.0}}"
THROTTLE_RAMP="${AUDI_CAR_THROTTLE_RAMP:-10.0}"
STEERING_RAMP="${AUDI_CAR_STEERING_RAMP:-50.0}"  # normalized %/s (= raw 40 %/s at +/-80 endpoints)
VERIFIED_THROTTLE=20.0   # until physical stopping verification
VERIFIED_STEERING=100.0  # normalized: +/-100 = the controller's verified raw endpoints
# Autorepeat must start before the 180 ms teleop deadman expires, otherwise a
# held key produces a pulse, a gap, then motion. The deadman itself is unchanged.
KEY_REPEAT_DELAY_MS="${AUDI_CAR_KEY_REPEAT_DELAY_MS:-150}"
KEY_REPEAT_INTERVAL_MS="${AUDI_CAR_KEY_REPEAT_INTERVAL_MS:-25}"
LOCK_FILE="${XDG_RUNTIME_DIR:-/tmp}/audi-car-keyboard-${UID}.lock"
CONTROLLER_LOG="${XDG_RUNTIME_DIR:-/tmp}/audi-car-controller.log"
KB_SCHEMA="org.gnome.desktop.peripherals.keyboard"
controller_pid=""
saved_delay=""
saved_interval=""

source "$ROOT/setup_env.sh"
source "$ROOT/controller_lib.sh"

exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  printf 'Keyboard startup is already running; refusing to create duplicate nodes.\n' >&2
  exit 1
fi

python3 - "$THROTTLE_LIMIT" "$STEERING_LIMIT" "$THROTTLE_STEP" "$STEERING_STEP" \
    "$THROTTLE_RAMP" "$STEERING_RAMP" "$VERIFIED_THROTTLE" "$VERIFIED_STEERING" "${AUDI_CAR_ALLOW_UNVERIFIED_LIMITS:-0}" <<'PY'
import math
import sys

*values, verified_t, verified_s, allow = sys.argv[1:]
throttle, steering, throttle_step, steering_step, throttle_ramp, steering_ramp = map(float, values)
if (not all(math.isfinite(v) and v > 0 for v in map(float, values))
        or throttle > 80.0 or steering > 100.0
        or throttle_step > throttle or steering_step > steering):
    raise SystemExit('Throttle at most 80%, steering at most 100% (normalized); steps no larger than limits; '
                     'ramps positive.')
if (throttle > float(verified_t) or steering > float(verified_s)) and allow != '1':
    raise SystemExit(f'Limits above the verified {verified_t}% throttle / {verified_s}% steering need '
                     'AUDI_CAR_ALLOW_UNVERIFIED_LIMITS=1 (after stopping is verified).')
PY

cleanup() {
  if [[ -n "$saved_delay" ]]; then
    gsettings set "$KB_SCHEMA" delay "$saved_delay" 2>/dev/null || true
    gsettings set "$KB_SCHEMA" repeat-interval "$saved_interval" 2>/dev/null || true
  fi
  if [[ -n "$controller_pid" ]] && kill -0 "$controller_pid" 2>/dev/null; then
    # '|| true': the terminal may already be gone, and the stop below must still run.
    printf '\nStopping the role-4 controller started by this script...\n' 2>/dev/null || true
    kill -INT "$controller_pid" 2>/dev/null || true
    wait "$controller_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

confirm() {
  local reply
  read -r -p "$1 [y/N] " reply
  [[ "$reply" == [yY] || "$reply" == [yY][eE][sS] ]]
}

node_count() {
  ros2 node list 2>/dev/null | grep -Fxc "$1" || true
}

controller_state() {
  python3 "$ROOT/controller_state.py" 5 2>/dev/null || true
}

if [[ "$(node_count /teleop_node)" != "0" ]]; then
  printf 'A teleop_node is already running (stale keyboard session).\n'
  confirm 'Stop it? This sends an emergency stop to the controller.' || exit 1
  pkill -INT -f 'lib/audi_car_ros/teleop_node' || true
  pkill -INT -f 'ros2 run audi_car_ros teleop_node' || true
  for _ in {1..20}; do
    [[ "$(node_count /teleop_node)" == "0" ]] && break
    sleep 0.5
  done
  if [[ "$(node_count /teleop_node)" != "0" ]]; then
    printf 'teleop_node is still present; close it manually.\n' >&2
    exit 1
  fi
fi

controller_count="$(controller_pids | wc -l)"
if (( controller_count > 1 )); then
  printf 'Multiple controller processes are running (%s); refusing. Run audi-controller-stop first.\n' \
    "$(controller_pids | tr '\n' ' ')" >&2
  exit 1
fi

if (( controller_count == 1 )); then
  hardware="$(ros2 param get /vehicle_actuation hardware 2>/dev/null | sed 's/^String value is: //')"
  port="$(ros2 param get /vehicle_actuation serial_port 2>/dev/null | sed 's/^String value is: //')"
  state="$(controller_state)"
  problem=""
  if [[ "$hardware" != "serial" || "$port" != "$SERIAL_PORT" ]]; then
    problem="not configured for the verified role-4 serial path"
  elif [[ "${AUDI_CAR_STEERING_ENDPOINT_CAL:-0}" == 1 ]]; then
    problem="not the endpoint-calibration controller (needs a fresh start in that mode)"
  elif [[ "$(ros2 param get /vehicle_actuation steering_endpoint_calibration 2>/dev/null)" == *True* ]]; then
    problem="the supervised steering ENDPOINT-CALIBRATION controller (raw range opened)"
  elif [[ "$state" == "FAULT" || -z "$state" ]]; then
    problem="faulted or unavailable (state: ${state:-none})"
  elif ! ros2 topic info /vehicle_actuation/teleop_command_percent 2>/dev/null \
      | grep -Eq '^Subscription count: [1-9][0-9]*$'; then
    problem="an outdated build without the keyboard command topic"
  fi
  if [[ -n "$problem" ]]; then
    printf 'The running actuation controller is %s.\n' "$problem"
    printf 'Confirm the vehicle is safe (wheels clear / supported, physical cutoff reachable).\n'
    confirm 'Stop it so a fresh role-4 controller can be started?' || exit 1
    if ! controller_stop || fuser -s "$SERIAL_PORT" 2>/dev/null; then
      printf 'Old controller did not exit or the port is still owned; stop it manually.\n' >&2
      exit 1
    fi
    controller_count=0
  else
    printf 'Reusing healthy role-4 controller (state: %s).\n' "$state"
  fi
fi

if (( controller_count == 0 )); then
  if [[ ! -e "$SERIAL_PORT" ]]; then
    printf 'Verified role-4 serial path is unavailable: %s\n' "$SERIAL_PORT" >&2
    exit 1
  fi
  if ! command -v fuser >/dev/null || fuser -s "$SERIAL_PORT"; then
    printf 'Role-4 serial path is already owned or cannot be checked; refusing duplicate access.\n' >&2
    exit 1
  fi

  printf 'Starting role-4 controller (log: %s); ~15 s identification + neutral init...\n' \
    "$CONTROLLER_LOG"
  # AUDI_CAR_ACTUATION_CONFIG (Jetson): config with hardware/port set, see jetson_vehicle.sh.
  run_detached ros2 launch audi_car_ros actuation.launch.py ${AUDI_CAR_ACTUATION_CONFIG:+config:="$AUDI_CAR_ACTUATION_CONFIG"} \
    hardware:=serial serial_port:="$SERIAL_PORT" >"$CONTROLLER_LOG" 2>&1 &
  controller_pid=$!

  ready=false
  last=""
  for _ in {1..60}; do
    if ! kill -0 "$controller_pid" 2>/dev/null; then
      printf 'Actuation launch exited before the controller became ready:\n' >&2
      tail -n 15 "$CONTROLLER_LOG" >&2
      exit 1
    fi
    state="$(controller_state)"
    [[ -n "$state" && "$state" != "$last" ]] && printf '  controller: %s\n' "$state" && last="$state"
    case "$state" in
      DISARMED|ARMED)
        ready=true
        break
        ;;
      FAULT)
        printf 'Actuation controller entered FAULT:\n' >&2
        grep -E 'FAULT|ERROR' "$CONTROLLER_LOG" | tail -n 5 >&2
        exit 1
        ;;
    esac
    sleep 0.5
  done
  if [[ "$ready" != "true" ]]; then
    printf 'Timed out waiting for a ready role-4 controller.\n' >&2
    exit 1
  fi
fi

# Keyboard authority must not exceed what the controller itself enforces.
ctrl_limits="$(for n in throttle_limit steering_limit; do
  ros2 param get /vehicle_actuation "$n" 2>/dev/null | awk '{print $NF}'; done | tr '\n' ' ')"
if ! python3 -c 'import sys; t,s,ct,cs=map(float,sys.argv[1:]); sys.exit(not (t<=ct and s<=cs))' \
    "$THROTTLE_LIMIT" "$STEERING_LIMIT" $ctrl_limits 2>/dev/null; then
  printf 'Keyboard limits (%s/%s%%) exceed controller limits (%s) or they could not be read.\n' \
    "$THROTTLE_LIMIT" "$STEERING_LIMIT" "${ctrl_limits:-unknown}" >&2
  exit 1
fi

# Never drive against a mock: Foxy lets a node-specific YAML 'hardware: mock' override
# launch arguments, so verify what the running controller actually opened.
hardware="$(ros2 param get /vehicle_actuation hardware 2>/dev/null | sed 's/^String value is: //')"
port="$(ros2 param get /vehicle_actuation serial_port 2>/dev/null | sed 's/^String value is: //')"
if [[ "$hardware" != "serial" || "$port" != "$SERIAL_PORT" ]]; then
  printf 'Controller is hardware=%s port=%s, not the role-4 serial board %s; refusing.\n' \
    "${hardware:-?}" "${port:-?}" "$SERIAL_PORT" >&2
  exit 1
fi

if ! ros2 topic info /vehicle_actuation/teleop_command_percent 2>/dev/null \
  | grep -Eq '^Subscription count: [1-9][0-9]*$'; then
  printf 'The running actuation node lacks the dedicated keyboard command subscription; rebuild and restart.\n' >&2
  exit 1
fi

if [[ -n "${SSH_CONNECTION:-}" ]]; then
  # Over SSH the keystrokes (and autorepeat) come from the laptop: jetson.sh drive sets
  # the laptop's repeat delay. Never touch the vehicle computer's desktop settings.
  printf 'Remote session: key repeat is set by the laptop wrapper.\n'
elif command -v gsettings >/dev/null \
    && saved_delay="$(gsettings get "$KB_SCHEMA" delay 2>/dev/null | awk '{print $NF}')" \
    && saved_interval="$(gsettings get "$KB_SCHEMA" repeat-interval 2>/dev/null | awk '{print $NF}')" \
    && [[ -n "$saved_delay" && -n "$saved_interval" ]]; then
  gsettings set "$KB_SCHEMA" delay "$KEY_REPEAT_DELAY_MS"
  gsettings set "$KB_SCHEMA" repeat-interval "$KEY_REPEAT_INTERVAL_MS"
  printf 'Key repeat set to %s ms delay / %s ms interval (restored to %s/%s on exit).\n' \
    "$KEY_REPEAT_DELAY_MS" "$KEY_REPEAT_INTERVAL_MS" "$saved_delay" "$saved_interval"
else
  saved_delay=""
  printf 'WARNING: could not shorten key-repeat delay; held keys will pulse before moving.\n' >&2
fi

if [[ "${AUDI_CAR_CONTROLLER_ONLY:-0}" == 1 ]]; then
  # Same verified serial role-4 controller, no keyboard: for RQT/dashboard bench use.
  printf '\nController-only: role-4 serial controller %s is %s. No teleop started.\n' \
    "$SERIAL_PORT" "$(python3 "$ROOT/controller_state.py" 5 2>/dev/null || echo '?')"
  if [[ -z "$controller_pid" ]]; then
    printf 'Controller was already running (not owned by this command).\n'
    exit 0
  fi
  if [[ "${AUDI_CAR_CONTROLLER_DETACH:-0}" == 1 ]]; then
    controller_pid=""  # fully verified: hand it over, so cleanup() no longer stops it
    printf 'It keeps running after this terminal/SSH session closes. Stop it with audi-controller-stop.\n'
    exit 0
  fi
  # Release the startup lock so audi-drive can reuse this controller meanwhile.
  exec 9>&-
  printf 'Keep this terminal open. Ctrl-C stops the controller (neutral on shutdown).\n'
  wait "$controller_pid" || true
  exit 0
fi

printf '\nReady. HOLD keys to move; release returns that axis to neutral within 180 ms.\n'
printf '  E arm | W fwd | S rev | A left | D right | Space neutral | Q e-stop | Esc stop+exit\n'
printf 'Max throttle ±%s%% (step %s%%, ramp %s%%/s), max steering ±%s%% (step %s%%, ramp %s%%/s).\n' \
  "$THROTTLE_LIMIT" "$THROTTLE_STEP" "$THROTTLE_RAMP" "$STEERING_LIMIT" "$STEERING_STEP" "$STEERING_RAMP"
printf 'Units: percent of actuator range (byte = trunc((pct+100)*0.9), 90 = neutral); not m/s or rad.\n\n'
ros2 run audi_car_ros teleop_node --ros-args \
  -p throttle_limit:="$THROTTLE_LIMIT" \
  -p steering_limit:="$STEERING_LIMIT" \
  -p throttle_step:="$THROTTLE_STEP" \
  -p step:="$STEERING_STEP" \
  -p throttle_ramp_pct_per_s:="$THROTTLE_RAMP" \
  -p steering_ramp_pct_per_s:="$STEERING_RAMP" \
  ${AUDI_CAR_KEY_STATE_FIFO:+-p key_state_fifo:="$AUDI_CAR_KEY_STATE_FIFO"} || true
