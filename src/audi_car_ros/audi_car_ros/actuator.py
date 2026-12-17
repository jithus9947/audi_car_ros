"""Link to the AADC actuator Arduino (role 4); no ROS dependencies.

Identifies the board, holds neutral while the ESC initializes, then writes whatever
setpoint it is given on every tick together with the firmware watchdog.
"""
import time

from audi_car_ros.protocol import (
    ACTUATOR_BOARD, Command, Decoder, actuator_frame, parse_error, parse_info,
    percent_to_servo,
)

NEUTRAL = 90


class Actuator:
    """Use from one thread. `ready` becomes True by itself; `stop_reason` is final:
    after an emergency stop or a link failure only a process restart recovers."""

    def __init__(self, transport, expected_version=-1, boot_wait=2.0, handshake_timeout=5.0,
                 startup_neutral=10.0, info_period=0.5, link_timeout=2.0,
                 clock=time.monotonic, trace=None):
        self.transport = transport
        self.expected_version = expected_version
        self.boot_wait, self.handshake_timeout = boot_wait, handshake_timeout
        self.startup_neutral = startup_neutral
        self.info_period, self.link_timeout = info_period, link_timeout
        self.clock, self.trace = clock, trace
        self.decoder = Decoder()
        self.ready = False
        self.stop_reason = None
        self.version = None          # set once the board identified itself
        self.lights = 0
        self._identified_at = self._last_info = None
        self._next_request = self._opened_at = clock()
        try:
            transport.open()
        except OSError as exc:
            self.stop(f'cannot open serial port: {exc}')

    @property
    def status(self):
        return 'stopped' if self.stop_reason else 'ready' if self.ready else 'starting'

    def tick(self, throttle=0.0, steering=0.0):
        """Read the board, then write percent setpoints (raw actuator range, +right)."""
        if self.stop_reason:
            return
        now = self.clock()
        if now - self._opened_at < self.boot_wait:
            return  # opening the port resets the Arduino
        try:
            for frame in self.decoder.feed(self.transport.read()):
                if frame.identifier == 0:
                    self._on_info(*parse_info(frame), now)
                elif frame.identifier == 1:
                    raise ValueError(f'Arduino error {parse_error(frame)}')
            if self.stop_reason:
                return
            if self.version is None:
                if now - self._opened_at >= self.boot_wait + self.handshake_timeout:
                    raise ValueError('board identification timed out')
            elif now - self._last_info >= self.link_timeout:
                raise ValueError('board stopped answering')
            if now >= self._next_request:
                self._send((Command.REQUEST,))
                self._next_request = now + self.info_period
            if self.version is None:
                return
            self.ready = now - self._identified_at >= self.startup_neutral
            if not self.ready:
                throttle = steering = 0.0
            self._send((Command.THROTTLE, percent_to_servo(throttle)),
                       (Command.STEERING, percent_to_servo(steering)),
                       (Command.LIGHT, self.lights), (Command.WATCHDOG, 1))
        except (OSError, ValueError) as exc:
            self.stop(f'actuator link failure: {exc}')

    def stop(self, reason):
        """Final stop: neutral, lights off, firmware emergency stop, port closed."""
        if self.stop_reason:
            return
        self.stop_reason, self.ready, self.lights = reason, False, 0
        try:
            if self.version is not None:
                self._send((Command.THROTTLE, NEUTRAL), (Command.STEERING, NEUTRAL),
                           (Command.LIGHT, 0), (Command.EMERGENCY_STOP, 1))
        except OSError:
            pass  # link already lost; the firmware watchdog is the remaining stop
        try:
            self.transport.close()
        except OSError:
            pass

    def _on_info(self, board, version, now):
        if board != ACTUATOR_BOARD:
            raise ValueError(f'wrong board ID {board}; expected {ACTUATOR_BOARD}')
        expected = self.expected_version if self.version is None else self.version
        if expected not in (-1, version):
            raise ValueError(f'unexpected firmware version {version}')
        if self.version is None:
            self.version, self._identified_at = version, now
        self._last_info = now

    def _send(self, *commands):
        self.transport.write(b''.join(actuator_frame(*command) for command in commands))
        if self.trace is not None:
            self.trace(commands)
