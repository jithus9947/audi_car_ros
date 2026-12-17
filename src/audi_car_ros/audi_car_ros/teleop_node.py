"""Foreground TTY teleop with explicit neutral arming and fail-closed input lease.

Keyboard repeat is not key-release feedback. Every accepted WASD key grants at
most 180 ms of nonzero motion publication; lease expiry returns to neutral while
the controller remains armed.
"""
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Vector3Stamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


MAX_AUTHORITY = 80.0  # Absolute keyboard THROTTLE ceiling; the controller limit is still enforced.
MAX_STEERING = 100.0  # Normalized steering (+/-100 = verified raw endpoints, mapped by the controller).


class InputLease:
    """Per-axis deadman lease with a time-based ramp.

    Holding a key moves its axis one step at most every step/ramp seconds, so key
    repeat rate and buffered/batched input cannot accelerate faster than the ramp.
    Moving toward zero (opposite key), lease expiry, neutral and stop are immediate.
    """

    def __init__(self, throttle_limit=20.0, steering_limit=20.0, step=1.0,
                 throttle_step=1.0, lease=0.18, throttle_ramp=10.0, steering_ramp=40.0):
        values = (throttle_limit, steering_limit, step, throttle_step, lease,
                  throttle_ramp, steering_ramp)
        if (not all(math.isfinite(v) and v > 0 for v in values)
                or throttle_limit > MAX_AUTHORITY or steering_limit > MAX_STEERING
                or lease > 0.18 or step > steering_limit or throttle_step > throttle_limit):
            raise ValueError('invalid teleop limits/step/ramp/lease')
        self.throttle_limit, self.steering_limit = throttle_limit, steering_limit
        self.step, self.throttle_step, self.lease = step, throttle_step, lease
        self.throttle_ramp, self.steering_ramp = throttle_ramp, steering_ramp
        self.reset()

    def reset(self):
        self.active = False
        self.throttle = self.steering = 0.0
        self.throttle_deadline = self.steering_deadline = 0.0
        self.throttle_changed = self.steering_changed = float('-inf')

    def arm(self, now):
        self.reset()
        self.active = True

    def expired(self, now):
        """True when either nonzero axis has outlived its own key lease."""
        return self.active and (
            (self.throttle != 0.0 and now >= self.throttle_deadline)
            or (self.steering != 0.0 and now >= self.steering_deadline))

    def expire(self, now):
        """Neutralize only the axes whose lease ran out; W/S never renew A/D and vice versa."""
        if not self.expired(now):
            return False
        if now >= self.throttle_deadline:
            self.throttle, self.throttle_deadline = 0.0, 0.0
            self.throttle_changed = float('-inf')
        if now >= self.steering_deadline:
            self.steering, self.steering_deadline = 0.0, 0.0
            self.steering_changed = float('-inf')
        return True

    def hold(self, keys, now):
        """Native key-state input: renew/ramp each held axis independently; an axis
        with no key (or both opposite keys) held returns to neutral immediately."""
        if not self.active:
            return False
        for positive, negative, axis in (('w', 's', 'throttle'), ('d', 'a', 'steering')):
            held = (positive in keys) != (negative in keys)
            if held:
                self.key(positive if positive in keys else negative, now)
            else:
                setattr(self, axis, 0.0)
                setattr(self, f'{axis}_deadline', 0.0)
                setattr(self, f'{axis}_changed', float('-inf'))
        return True

    def neutral(self):
        self.throttle = self.steering = 0.0
        self.throttle_deadline = self.steering_deadline = 0.0
        self.throttle_changed = self.steering_changed = float('-inf')

    @staticmethod
    def _ramp(value, direction, step, limit, ramp, changed, now):
        """Return (new value, change time) for one held-key event on one axis."""
        if value * direction < 0:
            return 0.0, now  # reversing or braking: straight to neutral, never ramped
        if now - changed < step / ramp - 1e-9:
            return value, changed  # held, but the ramp does not allow another step yet
        return max(-limit, min(limit, round(value + direction * step, 6))), now

    def key(self, key, now):
        if not self.active or key not in 'wasd':
            return False
        if key in 'ws':
            self.throttle, self.throttle_changed = self._ramp(
                self.throttle, 1 if key == 'w' else -1, self.throttle_step,
                self.throttle_limit, self.throttle_ramp, self.throttle_changed, now)
            self.throttle_deadline = now + self.lease if self.throttle != 0.0 else 0.0
        else:
            # Fitted vehicle: positive steering is physically right; A=left, D=right.
            self.steering, self.steering_changed = self._ramp(
                self.steering, -1 if key == 'a' else 1, self.step,
                self.steering_limit, self.steering_ramp, self.steering_changed, now)
            self.steering_deadline = now + self.lease if self.steering != 0.0 else 0.0
        return True


class TeleopNode(Node):
    def __init__(self, **kwargs):
        super().__init__('teleop_node', **kwargs)
        def param(name, value):
            return self.declare_parameter(name, value,
                ParameterDescriptor(read_only=True)).value
        self.controls = InputLease(param('throttle_limit', 20.0),
                                   param('steering_limit', 20.0), param('step', 1.0),
                                   param('throttle_step', 1.0),
                                   throttle_ramp=param('throttle_ramp_pct_per_s', 10.0),
                                   steering_ramp=param('steering_ramp_pct_per_s', 40.0))
        if self.get_parameter('use_sim_time').value:
            raise ValueError('teleop requires wall-clock stamps')
        self.command_pub = self.create_publisher(Vector3Stamped,
            '/vehicle_actuation/teleop_command_percent', 1)
        self.stop_pub = self.create_publisher(Bool, '/vehicle_actuation/emergency_stop', 1)
        self.arm_client = self.create_client(SetBool, '/vehicle_actuation/arm')
        self.arm_started = None
        self.arm_future = None
        self.faulted = False
        self.controller_state = '?'
        self._status_text = None
        self.key_state_fifo = self.declare_parameter(
            'key_state_fifo', '', ParameterDescriptor(read_only=True)).value
        self._fifo_buffer = b''
        self._fifo_offset = None
        self.window_keys = ''
        self.create_subscription(String, '/vehicle_actuation/state',
            lambda msg: setattr(self, 'controller_state', msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        c = self.controls
        self.get_logger().info(
            f'W/S throttle {c.throttle_step:g}% steps ramped at {c.throttle_ramp:g}%/s, '
            f'A/D steering {c.step:g}% steps at {c.steering_ramp:g}%/s; '
            f'max throttle {c.throttle_limit:g}%, max steering {c.steering_limit:g}%. '
            'E: explicit neutral arm; '
            'Space: neutral; Q/R: latched stop; ESC/Ctrl-C: stop and exit. '
            '180 ms deadman for nonzero motion; expiry returns to neutral while armed. '
            'Signs are not verified physical directions. Use one command owner.')

    def publish(self):
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.vector.x = self.controls.throttle
        msg.vector.y = self.controls.steering
        self.command_pub.publish(msg)

    def stop(self):
        self.controls.reset()
        self.arm_started = None
        if self.arm_future is not None:
            self.arm_future.cancel()
            self.arm_future = None
        self.faulted = True
        if rclpy.ok(context=self.context):
            self.publish()
            self.stop_pub.publish(Bool(data=True))

    def key(self, key, now):
        if key in ('q', 'r', '\x1b', '\x03', ''):
            self.stop()
            return key not in ('\x1b', '\x03', '')
        if key == ' ':
            self.controls.neutral()
            self.publish()
            return True
        if self.controls.expire(now):
            self.publish()
        if (key == 'e' and not self.faulted and not self.controls.active
                and self.arm_started is None):
            self.controls.reset()
            self.arm_started = now
        else:
            self.controls.key(key, now)
        return True

    def step(self, now):
        if self.controls.expire(now):
            self.publish()  # released axis returns to neutral; controller remains armed
        if self.arm_started is not None:
            if now - self.arm_started >= 1.0:
                self.get_logger().error(
                    'Arm timed out after 1 s (subscribers=%d, service_ready=%s, request_sent=%s)'
                    % (self.command_pub.get_subscription_count(),
                       self.arm_client.service_is_ready(), self.arm_future is not None))
                self.stop()
                return
            self.publish()  # fresh neutral before and throughout bounded arming
            if (self.arm_future is None and now - self.arm_started >= 0.1
                    and self.command_pub.get_subscription_count() > 0
                    and self.arm_client.service_is_ready()):
                self.arm_future = self.arm_client.call_async(SetBool.Request(data=True))
            if self.arm_future is not None and self.arm_future.done():
                response = self.arm_future.result()
                self.arm_started = self.arm_future = None
                if response is not None and response.success:
                    self.controls.arm(now)
                    self.get_logger().info('Armed: input lease started')
                else:
                    self.stop()
                    self.get_logger().error('Arm refused by controller: %s' % (
                        response.message if response is not None else 'no response'))
        elif self.controls.active:
            # Stay armed at neutral until a WASD key grants a bounded motion lease.
            self.publish()
        # Idle/fault never refreshes command stamps.

    def show_status(self):
        lease = ('LATCHED-STOP' if self.faulted else 'arming...' if self.arm_started is not None
                 else 'teleop-armed' if self.controls.active else 'press E to arm')
        c = self.controls
        text = (f'THR {c.throttle:+5.1f}% (max {c.throttle_limit:g}%) | '
                f'STEER {c.steering:+5.1f}% (max {c.steering_limit:g}%) | '
                f'controller {self.controller_state:<9} | {lease}'
                + (f' | keys [{self.window_keys or "-":<4}]' if self.key_state_fifo else ''))
        if text != self._status_text:
            self._status_text = text
            sys.stderr.write('\r\x1b[2K' + text)
            sys.stderr.flush()

    # The ramp is time-based, so batched keys cannot add more than one step. Wi-Fi
    # power save batches ~100-250 ms of autorepeat normally; more than ~0.5 s of
    # repeats (25 ms) in one read is a real stall backlog and is discarded to neutral.
    MAX_MOTION_BURST = 20

    def handle_input(self, data, now):
        """Process one raw read; returns False to exit. EOF (closed SSH pty) stops."""
        if not data:
            return self.key('', now)
        data = data.lower()
        if sum(c in 'wasd' for c in data) > self.MAX_MOTION_BURST:
            self.controls.neutral()
            self.publish()
            self.get_logger().warning('discarded >0.5 s input backlog (network stall); neutral')
            data = ''.join(c for c in data if c not in 'wasd')
        for c in data:
            if not self.key(c, now):
                return False
        return True

    MAX_KEY_STATE_AGE_MS = 150.0  # beyond the lowest observed laptop->Jetson delay

    def handle_key_state(self, data, now):
        """Lines from the laptop key window: 'K <ms> <keys>' (held keys, 50 Hz),
        'E <ms>' arm, 'N' neutral, 'Q' latched stop, 'X' window closed/focus lost.
        Only the newest fresh K line of a batch counts; late lines never renew a lease."""
        self._fifo_buffer += data
        *lines, self._fifo_buffer = self._fifo_buffer.split(b'\n')
        newest = None
        for raw in lines:
            parts = raw.decode('ascii', errors='ignore').split()
            if not parts:
                continue
            kind = parts[0]
            age = None
            if len(parts) > 1:
                try:
                    sent = float(parts[1])
                except ValueError:
                    continue
                delta = now * 1000.0 - sent
                self._fifo_offset = delta if self._fifo_offset is None else min(self._fifo_offset, delta)
                age = delta - self._fifo_offset
            if kind == 'Q':
                self.stop()
            elif kind in ('N', 'X'):
                self.window_keys = ''
                self.controls.neutral()
                self.publish()
            elif kind == 'E' and age is not None and age <= self.MAX_KEY_STATE_AGE_MS:
                self.key('e', now)
            elif kind == 'K' and age is not None and age <= self.MAX_KEY_STATE_AGE_MS:
                newest = ''.join(parts[2:3]).lower()
        if newest is not None:
            self.window_keys = newest
            if self.controls.hold(newest, now):
                self.publish()

    def _open_fifo(self):
        path = self.key_state_fifo
        if os.path.exists(path):
            os.unlink(path)
        os.mkfifo(path, 0o600)
        # O_RDWR keeps the FIFO open (no EOF spin) while the laptop window reconnects.
        return os.open(path, os.O_RDWR | os.O_NONBLOCK)

    def key_loop(self, stream=sys.stdin):
        if not stream.isatty():
            raise RuntimeError('foreground TTY required; use ros2 run, not piped ros2 launch')
        fd = stream.fileno()
        settings = termios.tcgetattr(fd)
        fifo = self._open_fifo() if self.key_state_fifo else None
        try:
            tty.setcbreak(fd)
            termios.tcflush(fd, termios.TCIFLUSH)
            self.publish()  # startup neutral, does not arm
            while rclpy.ok(context=self.context):
                rclpy.spin_once(self, timeout_sec=0.01)
                now = time.monotonic()
                self.step(now)  # expiry before reading: queued keys cannot revive lease
                # Raw fd reads: a text-layer read(1) can hide buffered keys from select().
                ready = select.select([fd] + ([fifo] if fifo is not None else []), [], [], 0.01)[0]
                if fifo is not None and fifo in ready:
                    self.handle_key_state(os.read(fifo, 4096), time.monotonic())
                if fd in ready:
                    data = os.read(fd, 256).decode('ascii', errors='ignore')
                    if not self.handle_input(data, time.monotonic()):
                        break
                self.show_status()
        finally:
            try:
                self.stop()
            finally:
                termios.tcsetattr(fd, termios.TCSANOW, settings)
                if fifo is not None:
                    os.close(fifo)
                    try:
                        os.unlink(self.key_state_fifo)
                    except OSError:
                        pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TeleopNode()
        node.key_loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.stop()
                # Give best-effort stop delivery a short, bounded executor window.
                until = time.monotonic() + 0.1
                while rclpy.ok() and time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.01)
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
