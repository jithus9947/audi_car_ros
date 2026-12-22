"""Legacy AADC Arduino wire protocol; no ROS or serial dependencies.

Frame on the wire: STX(0x02), byte-stuffed body, ETX(0x03). Inside the body every 0x02, 0x03 and
0x1B is preceded by ESC(0x1B). Unstuffed body (at most MAX_FRAME bytes):

    id:u8  len:u8  timestamp:u32 LE  payload[len]  fletcher16:u16 LE (over id..payload)

Reconstructed from the original AADC host code (aadcBase/arduino/helper/arduino_protocol.h,
arduino_com_helpers.h, arduino_com_client.cpp); no firmware source was available. Behaviour, including
float rounding, deliberately matches that code so the unmodified firmware sees identical bytes.
"""
from __future__ import annotations  # Python 3.8 (Jetson/Foxy) support

from dataclasses import dataclass
from enum import IntEnum
import math
import struct

STX, ETX, ESC = 0x02, 0x03, 0x1B
MAX_FRAME = 128  # Unescaped header + payload + checksum.
HEADER = struct.Struct('<BBI')
CHECKSUM = struct.Struct('<H')
ACTUATOR_BOARD = 4
VALID_LIGHT_MASK = 0x3D


class Command(IntEnum):
    WATCHDOG = 1
    EMERGENCY_STOP = 2
    REQUEST = 3
    STEERING = 4
    THROTTLE = 5
    LIGHT = 6


@dataclass(frozen=True)
class Frame:
    identifier: int
    payload: bytes
    timestamp: int = 0


def fletcher16(data: bytes) -> int:
    """Fletcher-16 with the legacy 0xff representation of zero (not CRC-16)."""
    first = second = 0xFF
    for value in data:
        first += value
        first = (first & 0xFF) + (first >> 8)
        second += first
        second = (second & 0xFF) + (second >> 8)
    first = (first & 0xFF) + (first >> 8)
    second = (second & 0xFF) + (second >> 8)
    return (second << 8) | first


def encode(frame: Frame) -> bytes:
    if len(frame.payload) > MAX_FRAME - HEADER.size - CHECKSUM.size:
        raise ValueError('payload exceeds legacy frame capacity')
    body = HEADER.pack(frame.identifier, len(frame.payload), frame.timestamp) + frame.payload
    body += CHECKSUM.pack(fletcher16(body))
    stuffed = bytearray([STX])
    for value in body:
        if value in (STX, ETX, ESC):
            stuffed.append(ESC)
        stuffed.append(value)
    stuffed.append(ETX)
    return bytes(stuffed)


def decode_body(body: bytes) -> Frame:
    if not HEADER.size + CHECKSUM.size <= len(body) <= MAX_FRAME:
        raise ValueError('invalid frame size')
    identifier, size, timestamp = HEADER.unpack_from(body)
    if len(body) != HEADER.size + size + CHECKSUM.size:
        raise ValueError('payload length mismatch')
    if CHECKSUM.unpack_from(body, len(body) - 2)[0] != fletcher16(body[:-2]):
        raise ValueError('checksum mismatch')
    return Frame(identifier, body[HEADER.size:-2], timestamp)


class Decoder:
    """Bounded incremental decoder: tolerates fragmentation, noise and resync."""

    def __init__(self):
        self.errors = 0
        self.reset()

    def reset(self):
        self._active = False
        self._escaped = False
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[Frame]:
        frames = []
        for value in data:
            if not self._active:
                if value == STX:
                    self._active = True
                continue
            if self._escaped:
                self._escaped = False
                if value not in (STX, ETX, ESC):
                    self.errors += 1
                    self.reset()
                    continue
                self._buffer.append(value)
            elif value == STX:
                self.errors += 1
                self._buffer.clear()
            elif value == ESC:
                self._escaped = True
            elif value == ETX:
                try:
                    frames.append(decode_body(bytes(self._buffer)))
                except ValueError:
                    self.errors += 1
                self.reset()
            else:
                self._buffer.append(value)
            if len(self._buffer) > MAX_FRAME:
                self.errors += 1
                self.reset()
        return frames


def percent_to_servo(value: float) -> int:
    """Actuator percent [-100, 100] -> servo byte [0, 180]; 0 % = 90 (neutral).

    byte = trunc(f32(f32(clamp(p) + 100) * 0.9)), reproducing the legacy float32 arithmetic.
    The truncation makes neighbouring percents share a byte (10 % and 11 % both give 99).
    This is a wire conversion only, not an SI (m/s or rad) mapping.
    """
    if not math.isfinite(value):
        raise ValueError('actuator percentage must be finite')

    def f32(number):
        return struct.unpack('<f', struct.pack('<f', number))[0]

    value = f32(max(-100.0, min(100.0, value)))
    return int(f32(f32(value + 100.0) * f32(0.9)))


def actuator_frame(command: Command, value: int = 1) -> bytes:
    """Encode one role-4 command; values outside what the legacy host ever sent are rejected."""
    if command == Command.REQUEST:
        return encode(Frame(command, b''))
    if command in (Command.STEERING, Command.THROTTLE):
        if not 0 <= value <= 180:
            raise ValueError('servo byte outside [0, 180]')
    elif command == Command.LIGHT:
        if not 0 <= value <= 255 or value & ~VALID_LIGHT_MASK:
            raise ValueError('undefined light bits')
    elif command in (Command.WATCHDOG, Command.EMERGENCY_STOP):
        if value != 1:
            raise ValueError('only the evidenced trigger value 1 is supported')
    else:
        raise ValueError('unsupported actuator command')
    return encode(Frame(command, bytes([value])))


def parse_info(frame: Frame) -> tuple[int, int]:
    if frame.identifier != 0 or len(frame.payload) != 3:
        raise ValueError('invalid board information frame')
    return struct.unpack('<BH', frame.payload)


def parse_error(frame: Frame) -> int:
    if frame.identifier != 1 or len(frame.payload) != 1:
        raise ValueError('invalid board error frame')
    return struct.unpack('<b', frame.payload)[0]

# Sensor-board protocol additions recovered from the original AADC headers and
# legacy Python bridge. They share the exact Frame/Decoder/Fletcher implementation above.
class ArduinoId(IntEnum):
    NO_NAME = 0
    FRONT_US = 1
    FRONT_IMU = 2
    CENTER_MEASUREMENT = 3
    CENTER_ACTUATORS = 4
    REAR_US = 5
    REAR_IMU_WHEELENC = 6
    TOP_RIGHT_OF_WAY = 7


class SensorId(IntEnum):
    INFO = 0
    ERROR = 1
    US_FRONT_LEFT = 2
    US_FRONT_CENTER_LEFT = 3
    US_FRONT_CENTER = 4
    US_FRONT_CENTER_RIGHT = 5
    US_FRONT_RIGHT = 6
    US_REAR_RIGHT = 7
    US_REAR_CENTER_RIGHT = 8
    US_REAR_CENTER = 9
    US_REAR_CENTER_LEFT = 10
    US_REAR_LEFT = 11
    US_SIDE_LEFT = 12
    US_SIDE_RIGHT = 13
    WHEEL_RIGHT = 14
    WHEEL_LEFT = 15
    IMU = 16
    VOLT_ACTUATOR = 17
    VOLT_ACTUATOR_CELL1 = 18
    VOLT_ACTUATOR_CELL2 = 19
    VOLT_SENSORS = 20
    VOLT_SENSORS_CELL1 = 21
    VOLT_SENSORS_CELL2 = 22
    VOLT_SENSORS_CELL3 = 23
    VOLT_SENSORS_CELL4 = 24
    VOLT_SENSORS_CELL5 = 25
    VOLT_SENSORS_CELL6 = 26


US_SENSOR_IDS = frozenset(range(SensorId.US_FRONT_LEFT, SensorId.US_SIDE_RIGHT + 1))
VOLTAGE_SENSOR_IDS = frozenset(range(SensorId.VOLT_ACTUATOR, SensorId.VOLT_SENSORS_CELL6 + 1))
US_TOPIC_NAMES = {
    SensorId.US_FRONT_LEFT: 'front_left', SensorId.US_FRONT_CENTER_LEFT: 'front_center_left',
    SensorId.US_FRONT_CENTER: 'front_center', SensorId.US_FRONT_CENTER_RIGHT: 'front_center_right',
    SensorId.US_FRONT_RIGHT: 'front_right', SensorId.US_REAR_RIGHT: 'rear_right',
    SensorId.US_REAR_CENTER_RIGHT: 'rear_center_right', SensorId.US_REAR_CENTER: 'rear_center',
    SensorId.US_REAR_CENTER_LEFT: 'rear_center_left', SensorId.US_REAR_LEFT: 'rear_left',
    SensorId.US_SIDE_LEFT: 'side_left', SensorId.US_SIDE_RIGHT: 'side_right',
}
VOLTAGE_TOPIC_NAMES = {
    SensorId.VOLT_ACTUATOR: 'actuator', SensorId.VOLT_ACTUATOR_CELL1: 'actuator_cell1',
    SensorId.VOLT_ACTUATOR_CELL2: 'actuator_cell2', SensorId.VOLT_SENSORS: 'sensors',
    SensorId.VOLT_SENSORS_CELL1: 'sensors_cell1', SensorId.VOLT_SENSORS_CELL2: 'sensors_cell2',
    SensorId.VOLT_SENSORS_CELL3: 'sensors_cell3', SensorId.VOLT_SENSORS_CELL4: 'sensors_cell4',
    SensorId.VOLT_SENSORS_CELL5: 'sensors_cell5', SensorId.VOLT_SENSORS_CELL6: 'sensors_cell6',
}


def decode_us(payload: bytes) -> int:
    if len(payload) != 2:
        raise ValueError('invalid ultrasonic payload')
    return struct.unpack('<h', payload)[0]


def decode_wheel(payload: bytes) -> tuple[int, int]:
    if len(payload) != 5:
        raise ValueError('invalid wheel payload')
    return struct.unpack('<Ib', payload)


def decode_imu(payload: bytes) -> tuple[float, ...]:
    if len(payload) != 48:
        raise ValueError('invalid IMU payload')
    return struct.unpack('<12f', payload)


def decode_voltage(payload: bytes) -> int:
    if len(payload) != 2:
        raise ValueError('invalid voltage payload')
    return struct.unpack('<H', payload)[0]
