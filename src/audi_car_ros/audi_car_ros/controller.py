"""Single-owner actuation state machine, independently testable without ROS."""
from __future__ import annotations  # Python 3.8 (Jetson/Foxy) support

from dataclasses import dataclass
from enum import Enum
import math
import time

from audi_car_ros.serial_transport import Transport
from audi_car_ros.protocol import (
    ACTUATOR_BOARD, Command, Decoder, actuator_frame, parse_error, parse_info,
    percent_to_servo,
)


class State(str, Enum):
    BOOT_WAIT = 'BOOT_WAIT'
    IDENTIFYING = 'IDENTIFYING'
    STARTUP_NEUTRAL = 'STARTUP_NEUTRAL'
    DISARMED = 'DISARMED'
    ARMED = 'ARMED'
    FAULT = 'FAULT'
    CLOSED = 'CLOSED'


@dataclass(frozen=True)
class Settings:
    boot_wait: float = 2.0
    handshake_timeout: float = 5.0
    startup_neutral: float = 10.0
    command_timeout: float = 0.25
    info_period: float = 0.5
    link_timeout: float = 2.0
    max_tick_gap: float = 0.2
    throttle_limit: float = 20.0
    steering_limit: float = 100.0
    # Normalized user steering (+/-100 %) maps linearly to these RAW Arduino-percent
    # endpoints (raw -100..+100 = servo byte 0..180, AADC: -100 most left). Only
    # physically verified endpoints belong here (S1 2026-12-16: -40 / +40).
    steering_raw_left: float = -40.0
    steering_raw_right: float = 40.0
    steering_raw_center: float = 0.0
    steering_endpoint_calibration: bool = False
    expected_version: int = -1

    def __post_init__(self):
        for name in ('boot_wait', 'startup_neutral'):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        for name in ('handshake_timeout', 'command_timeout', 'info_period',
                     'link_timeout', 'max_tick_gap', 'throttle_limit', 'steering_limit'):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if self.command_timeout > 0.5 or self.max_tick_gap > 0.25:
            raise ValueError('host timeouts must remain within the 500 ms watchdog window')
        if self.link_timeout <= self.info_period:
            raise ValueError('link_timeout must exceed info_period')
        if self.throttle_limit > 100 or self.steering_limit > 100:
            raise ValueError('percentage limits cannot exceed 100')
        if not (all(math.isfinite(v) for v in (self.steering_raw_left, self.steering_raw_center,
                                                self.steering_raw_right))
                and -100.0 <= self.steering_raw_left < self.steering_raw_center
                < self.steering_raw_right <= 100.0):
            raise ValueError('need -100 <= steering_raw_left < steering_raw_center '
                             '< steering_raw_right <= 100')
        if type(self.expected_version) is not int or not -1 <= self.expected_version <= 65535:
            raise ValueError('invalid expected firmware version')


class Controller:
    """All methods must run on one executor thread; clock must be monotonic.

    DISARMED sends neutral plus watchdog (not power isolation). Faults send
    neutral and the evidenced e-stop command once, then close the connection
    and cease watchdog traffic. There is intentionally no automatic reconnect
    or firmware e-stop release command.
    """

    def __init__(self, transport: Transport, settings=None, clock=time.monotonic,
                 tx_trace=None):
        self.transport = transport
        self.settings = settings or Settings()
        self.clock = clock
        self._tx_trace = tx_trace
        self.decoder = Decoder()
        self.state = State.BOOT_WAIT
        self.reason = 'waiting for serial boot settling'
        self.verified = False
        self.version = None
        self._opened = False
        self._command = None
        self._command_time = None
        self._lights = 0
        self._started = self._last_tick = clock()
        self._last_info = None
        self._next_request = self._started
        self._neutral_since = None
        self._ready_since = None
        self.tx_frames = 0
        self.rx_frames = 0
        self._fault_recoverable = False
        try:
            transport.open()
            self._opened = True
        except OSError as exc:
            self.fault(f'open failed: {exc}')

    def _send(self, *commands):
        frames = [(command[0], actuator_frame(*command)) for command in commands]
        self.transport.write(b''.join(frame for _, frame in frames))
        self.tx_frames += len(commands)
        if self._tx_trace is not None:
            for command, frame in frames:
                if command in (Command.THROTTLE, Command.EMERGENCY_STOP):
                    self._tx_trace(command, frame)

    def _close_transport(self):
        if self._opened:
            try:
                self.transport.close()
            except OSError:
                pass
            self._opened = False

    def fault(self, reason, *, recoverable=False):
        if self.state in (State.FAULT, State.CLOSED):
            return
        self.state = State.FAULT
        self.reason = reason
        self._fault_recoverable = recoverable
        self._command = None
        self._lights = 0
        if self.verified and self._opened:
            try:
                commands = [(Command.THROTTLE, 90), (Command.STEERING, 90),
                            (Command.LIGHT, 0)]
                # The verified Arduino protocol supports only asserted trigger=1.
                # Preserve it for critical/operator faults; recoverable input faults
                # request neutral and let the watchdog expire instead.
                if not recoverable:
                    commands.append((Command.EMERGENCY_STOP, 1))
                self._send(*commands)
            except OSError:
                # USB failure can prevent any host stop from reaching the MCU.
                pass
        self._close_transport()

    def accept_command(self, throttle: float, steering: float, source_age: float = 0.0) -> bool:
        """Accept percentages with an already-validated source age in seconds.

        ROS computes source age from a synchronized wall-clock stamp. Deduct it
        from the monotonic freshness budget rather than renewing a delayed sample.
        Non-ROS callers default to an immediate, locally generated command.
        """
        if not math.isfinite(throttle) or not math.isfinite(steering):
            self.fault('non-finite actuator command', recoverable=True)
            return False
        if self.state not in (State.DISARMED, State.ARMED):
            return False  # Never queue motion during startup or after a fault.
        if (abs(throttle) > self.settings.throttle_limit
                or abs(steering) > self.settings.steering_limit):
            self.fault('actuator command exceeds configured percentage limits', recoverable=True)
            return False
        if (not math.isfinite(source_age) or source_age < 0
                or source_age >= self.settings.command_timeout):
            self.fault('invalid or stale command source age', recoverable=True)
            return False
        now = self.clock()
        if (self.state == State.ARMED and self._command_time is not None
                and now - self._command_time >= self.settings.command_timeout):
            self.fault('actuator command timed out before replacement', recoverable=True)
            return False
        generated = now - source_age
        if generated < self._ready_since:
            return False  # Discard DDS samples originating before startup/disarm.
        self._command = (throttle, steering)
        self._command_time = generated
        return True

    def steering_raw(self, normalized: float) -> float:
        """Normalized user steering (+/-100, +right) -> raw Arduino percent."""
        s = self.settings
        end = s.steering_raw_right if normalized >= 0.0 else s.steering_raw_left
        return s.steering_raw_center + abs(normalized) / 100.0 * (end - s.steering_raw_center)

    def steering_normalized(self, raw: float):
        """Raw Arduino percent -> normalized, or None outside the verified endpoints."""
        s = self.settings
        end = s.steering_raw_right if raw >= s.steering_raw_center else s.steering_raw_left
        if (raw - s.steering_raw_center) * (end - s.steering_raw_center) < 0 or abs(
                raw - s.steering_raw_center) > abs(end - s.steering_raw_center) + 1e-9:
            return None
        value = 100.0 * (raw - s.steering_raw_center) / abs(end - s.steering_raw_center)
        return value

    @property
    def output_steering_percent(self) -> float:
        """Steering percent currently written (neutral unless ARMED with a command)."""
        if self.state == State.ARMED and self._command is not None:
            return self._command[1]
        return 0.0

    @property
    def lights(self) -> int:
        return self._lights

    def set_lights(self, mask: int) -> tuple[bool, str]:
        """Lights are non-motion outputs: allowed DISARMED or ARMED (board verified,
        startup neutral complete). Never in startup, FAULT or CLOSED, so an e-stop
        latch is never bypassed. An undefined mask is rejected (not a motion fault)."""
        try:
            actuator_frame(Command.LIGHT, mask)
        except (ValueError, TypeError):
            return False, f'undefined light mask {mask!r}; valid bits 0x01 head, 0x04 brake, 0x08 left, 0x10 right, 0x20 reverse'
        if self.state not in (State.DISARMED, State.ARMED):
            return False, f'lights unavailable in {self.state.value}: {self.reason}'
        self._lights = mask
        return True, f'light mask 0x{mask:02x} applied (sent every control tick)'

    def arm(self, enable: bool) -> tuple[bool, str]:
        if self.state not in (State.DISARMED, State.ARMED):
            return False, f'cannot arm/disarm in {self.state.value}; {self.reason}'
        if not enable:
            self.state = State.DISARMED
            self.reason = 'operator disarmed; neutral output, NOT power isolation'
            self._command = None
            self._command_time = None
            self._ready_since = self.clock()
            try:
                # Lights are non-motion and stay as set across disarm (cleared on fault).
                self._send((Command.THROTTLE, 90), (Command.STEERING, 90),
                           (Command.LIGHT, self._lights))
            except OSError as exc:
                self.fault(f'disarm write failed: {exc}')
                return False, self.reason
            return True, self.reason
        if self.state == State.ARMED:
            return True, 'already armed'
        if (self._command is None or self._command != (0.0, 0.0)
                or self.clock() - self._command_time >= self.settings.command_timeout):
            return False, 'publish a fresh exactly-neutral command after startup before arming'
        self.state = State.ARMED
        self.reason = 'armed; fresh commands required continuously'
        return True, self.reason

    def reset_fault(self) -> tuple[bool, str]:
        """Restart only a recoverable input fault; never restore prior motion."""
        if self.state != State.FAULT:
            return False, f'controller is {self.state.value}, not faulted'
        if not self._fault_recoverable:
            return False, 'fault is hardware- or operator-critical; restart required'
        now = self.clock()
        self.decoder = Decoder()
        self.verified = False
        self.version = None
        self._command = None
        self._command_time = None
        self._lights = 0
        self._started = self._last_tick = now
        self._last_info = None
        self._next_request = now
        self._neutral_since = None
        self._ready_since = None
        self.state = State.BOOT_WAIT
        self.reason = 'fault reset; re-identifying board before neutral initialization'
        self._fault_recoverable = False
        try:
            self.transport.open()
            self._opened = True
        except OSError as exc:
            self.state = State.FAULT
            self.reason = f'reset open failed: {exc}'
            self._fault_recoverable = True
            return False, self.reason
        return True, self.reason

    def tick(self):
        if self.state in (State.FAULT, State.CLOSED):
            return
        now = self.clock()
        gap = now - self._last_tick
        self._last_tick = now
        if gap < 0 or (self.verified and gap >= self.settings.max_tick_gap):
            self.fault('control loop missed its monotonic deadline')
            return
        try:
            if self.state == State.BOOT_WAIT:
                if now - self._started < self.settings.boot_wait:
                    return
                self.state = State.IDENTIFYING
                self.reason = 'requesting actuator board ID 4'
                self._identifying_since = now
            for frame in self.decoder.feed(self.transport.read()):
                self.rx_frames += 1
                if frame.identifier == 0:
                    board, version = parse_info(frame)
                    if board != ACTUATOR_BOARD:
                        self.fault(f'wrong board ID {board}; expected 4')
                        return
                    if (self.settings.expected_version != -1
                            and version != self.settings.expected_version):
                        self.fault(f'unexpected firmware version {version}')
                        return
                    if self.verified and version != self.version:
                        self.fault('firmware version changed on active link')
                        return
                    self._last_info = now
                    self.version = version
                    if not self.verified:
                        self.verified = True
                        self._neutral_since = now
                        self.state = State.STARTUP_NEUTRAL
                        self.reason = 'initializing ESC with neutral output'
                elif frame.identifier == 1:
                    self.fault(f'Arduino error {parse_error(frame)}')
                    return
                # Other sensor traffic is not actuator feedback and is ignored.
            if not self.verified:
                if now - self._identifying_since >= self.settings.handshake_timeout:
                    self.fault('board identification timed out')
                    return
            elif now - self._last_info >= self.settings.link_timeout:
                self.fault('board information heartbeat timed out')
                return
            if now >= self._next_request:
                self._send((Command.REQUEST,))
                self._next_request = now + self.settings.info_period
            if not self.verified:
                return
            if (self.state == State.STARTUP_NEUTRAL
                    and now - self._neutral_since >= self.settings.startup_neutral):
                self.state = State.DISARMED
                self.reason = 'startup complete; publish neutral then call arm'
                self._command = None
                self._command_time = None
                self._ready_since = now
            throttle = steering = 90
            if self.state == State.ARMED:
                if (self._command is None
                        or now - self._command_time >= self.settings.command_timeout):
                    self.fault('actuator command timed out', recoverable=True)
                    return
                throttle = percent_to_servo(self._command[0])
                steering = percent_to_servo(self.steering_raw(self._command[1]))
            # Neutral/setpoints precede watchdog, especially on startup.
            self._send((Command.THROTTLE, throttle), (Command.STEERING, steering),
                       (Command.LIGHT, self._lights), (Command.WATCHDOG, 1))
        except (OSError, ValueError) as exc:
            self.fault(f'communication failure: {exc}')

    def close(self):
        if self.state == State.CLOSED:
            return
        self.fault('node shutdown')
        self._close_transport()
        self.state = State.CLOSED
