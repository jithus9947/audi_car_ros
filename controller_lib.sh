# Role-4 controller process helpers, sourced by start_keyboard.sh and jetson_vehicle.sh.
# Processes, not the ROS graph, decide what exists: a faulted controller closes its serial
# port, and the ros2 daemon can miss a live node or list a dead one.

controller_pids()        { pgrep -u "$UID" -f '^[^ ]*python3[^ ]* [^ ]*/lib/audi_car_ros/actuation_node( |$)' || true; }
controller_launch_pids() { pgrep -u "$UID" -f '^[^ ]*python3[^ ]* [^ ]*/ros2 launch audi_car_ros actuation\.launch\.py( |$)' || true; }

# Run a command in its own session with default signals: survives SSH/terminal exit, yet still
# obeys SIGINT (bash starts background children with SIGINT ignored) and never inherits fd 9.
run_detached() {
  trap '' HUP  # until setsid has happened, a closing terminal could still kill it
  exec setsid python3 -c 'import os, signal, sys
for s in (signal.SIGINT, signal.SIGQUIT, signal.SIGHUP): signal.signal(s, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' "$@" < /dev/null 9>&-
}

# Graceful stop of every controller: SIGINT -> neutral, then port close. Never SIGKILLs, because
# that would skip the neutral frames. Returns 1 if something is still running.
controller_stop() {
  local pids i
  pids="$(controller_launch_pids)"
  [[ -n "$pids" ]] || pids="$(controller_pids)"
  [[ -n "$pids" ]] || return 0
  kill -INT $pids 2>/dev/null || true
  for ((i = 0; i < 40; i++)); do
    [[ -z "$(controller_pids)$(controller_launch_pids)" ]] && return 0
    # A node that outlived (or never had) its launch parent is interrupted directly.
    if ((i == 16)); then pids="$(controller_pids)"; [[ -z "$pids" ]] || kill -INT $pids 2>/dev/null || true; fi
    sleep 0.5
  done
  return 1
}
