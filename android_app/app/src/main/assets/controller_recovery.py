"""SSH-only supervisor for the existing Jetson controller scripts. Python 3.8 compatible.

No motion, reset API, configuration changes, sudo, or monitoring restarts.
stdin is a live operator-session heartbeat, not input to the controller scripts.
Losing it before COMMIT stops the controller again using its graceful stop procedure.
"""
import fcntl
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time


def report(text):
    try:
        print(text, flush=True)
    except (BrokenPipeError, OSError):
        pass  # A lost output channel must not prevent graceful controller cleanup.


def recover():
    root = Path(os.environ.get("AUDI_CAR_WORKSPACE", str(Path.home() / "audi_car/audi_car_ros")))
    script = root / "scripts" / "jetson_vehicle.sh"
    if not script.is_file():
        script = root / "jetson_vehicle.sh"  # deployments from before the scripts/ layout
    if not Path("/etc/nv_tegra_release").is_file():
        raise RuntimeError("Recovery requires the Jetson, not the laptop.")
    if not script.is_file() or not os.access(str(script), os.X_OK):
        raise RuntimeError("Missing or non-executable controller script: " + str(script))
    if not (root.parent / "jetson_hardware.env").is_file():
        raise RuntimeError("Verified Jetson hardware configuration is missing; identification is not run by Android.")
    lock_path = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / ("audi-android-recovery-%s.lock" % os.getuid())
    with os.fdopen(os.open(str(lock_path), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600), "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another phone recovery is in progress; no second restart was attempted.")

        child = None
        touched = False
        committed = False
        last_heartbeat = time.monotonic()
        pending = b""

        def watch(timeout=0.1, allow_commit=False):
            nonlocal last_heartbeat, pending
            if select.select([sys.stdin.buffer], [], [], timeout)[0]:
                data = os.read(sys.stdin.fileno(), 4096)
                if not data:
                    raise RuntimeError("SSH recovery channel closed; recovery cancelled.")
                pending += data
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    if line == b"PING":
                        last_heartbeat = time.monotonic()
                    elif line == b"COMMIT" and allow_commit:
                        return True
                    else:
                        raise RuntimeError("Recovery cancelled or invalid session message.")
            if time.monotonic() - last_heartbeat > 4:
                raise RuntimeError("Phone recovery heartbeat expired; no automatic recovery.")
            return False

        def run(action, timeout):
            nonlocal child, touched
            watch(0)
            touched = True
            # DEVNULL ensures an unexpected interactive prompt fails, never auto-confirms.
            child = subprocess.Popen(
                [str(script), action], stdin=subprocess.DEVNULL,
                stdout=sys.stdout, stderr=sys.stdout, start_new_session=True,
                env=dict(os.environ, PYTHONUNBUFFERED="1"))
            deadline = time.monotonic() + timeout
            while child.poll() is None:
                watch()
                if time.monotonic() > deadline:
                    raise RuntimeError(action + " timed out.")
            if child.returncode != 0:
                raise RuntimeError("%s exited %s; see script output above." % (action, child.returncode))
            child = None

        try:
            report("Stopping only the actuator controller gracefully; sensors/dashboard remain running.")
            run("controller-stop", 35)
            report("Starting controller through verified duplicate/serial-owner checks and startup neutral.")
            run("controller", 100)
            report("ANDROID_RECOVERY_READY_FOR_NEUTRAL")
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                if watch(allow_commit=True):
                    committed = True
                    report("Recovery committed after phone verified fresh ready status and neutral.")
                    return
            raise RuntimeError("Fresh ready/neutral confirmation timed out.")
        finally:
            if touched and not committed:
                # SSH-server hangup/termination must not interrupt graceful cleanup.
                for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
                    signal.signal(sig, signal.SIG_IGN)
                # Terminate only our startup wrapper, whose EXIT trap neutralizes its child.
                # The actual controller is stopped by controller-stop (SIGINT), never SIGKILL.
                if child is not None and child.poll() is None:
                    try:
                        os.killpg(child.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        child.wait(timeout=25)
                    except subprocess.TimeoutExpired:
                        report("Startup wrapper has not exited; keep propulsion OFF.")
                report("Recovery interrupted: gracefully stopping controller; keep propulsion OFF.")
                stop = subprocess.Popen(
                    [str(script), "controller-stop"], stdin=subprocess.DEVNULL,
                    stdout=sys.stdout, stderr=sys.stdout, start_new_session=True)
                try:
                    code = stop.wait(timeout=35)
                    if code:
                        report("Cleanup stop failed (%s); physical cutoff required." % code)
                except subprocess.TimeoutExpired:
                    report("Cleanup stop timed out; physical cutoff required. No forced kill used.")


if __name__ == "__main__":
    def interrupted(signum, frame):
        raise RuntimeError("SSH recovery interrupted by signal %s." % signum)

    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, interrupted)
    try:
        recover()
    except Exception as error:
        report("RECOVERY FAILED: " + str(error))
        sys.exit(1)
