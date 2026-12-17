"""Bounded serial transport and deterministic protocol-level mock.

Neither transport scans ports, flashes firmware, or changes hardware wiring.
"""

from collections import deque
import struct
from typing import Protocol

from audi_car_ros.protocol import (
    ACTUATOR_BOARD, Command, Decoder, Frame, actuator_frame, encode,
)


# Serial paths are explicit launch/configuration parameters.  The controller verifies
# role 4 and firmware before any actuation; sensor nodes verify their own role.
VERIFIED_CONTROL_LINE_DTR = True
VERIFIED_CONTROL_LINE_RTS = True



class Transport(Protocol):
    def open(self) -> None: ...
    def read(self, size: int = 4096) -> bytes: ...
    def write(self, data: bytes) -> None: ...
    def close(self) -> None: ...


class _SerialHandle:
    """115200 8N1 serial mechanics, isolated for in-memory unit testing.

    This class deliberately does not perform physical-path authorization.  It is
    not used by ROS nodes; production code must use ``SerialTransport`` below.
    """

    def __init__(self, port: str, *, dtr: bool = VERIFIED_CONTROL_LINE_DTR,
                 rts: bool = VERIFIED_CONTROL_LINE_RTS):
        if not isinstance(dtr, bool) or not isinstance(rts, bool):
            raise ValueError('serial DTR/RTS settings must be booleans')
        self.port = port
        self.dtr = dtr
        self.rts = rts
        self._serial = None

    def open(self):
        if self._serial is not None:
            raise OSError('serial transport is already open')
        import serial
        handle = serial.Serial(
            port=None, baudrate=115200, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0, write_timeout=0.05, xonxoff=False, rtscts=False,
            dsrdtr=False, exclusive=True,
        )
        # The approved role-3 diagnostic received valid protocol traffic only
        # with both control lines asserted. This is a host transport setting,
        # not proof of board role or actuator safety.
        try:
            handle.dtr = self.dtr
            handle.rts = self.rts
            handle.port = self.port
            handle.open()
        except Exception:
            handle.close()
            raise
        self._serial = handle

    def read(self, size=4096):
        if self._serial is None:
            raise OSError('serial transport is closed')
        return self._serial.read(size)

    def write(self, data):
        if self._serial is None:
            raise OSError('serial transport is closed')
        # A partial write is a fault, not success. Do not retry a frame suffix
        # after an ambiguous timeout; leave recovery to an explicit restart.
        if self._serial.write(data) != len(data):
            raise OSError('short serial write')

    def close(self):
        if self._serial is not None:
            handle, self._serial = self._serial, None
            handle.close()


class IdentificationTransport(_SerialHandle):
    """Request-only transport for an explicit candidate path."""
    def __init__(self, port: str, *, dtr: bool = VERIFIED_CONTROL_LINE_DTR,
                 rts: bool = VERIFIED_CONTROL_LINE_RTS):
        if not port:
            raise ValueError('serial_port is required for identification')
        super().__init__(port, dtr=dtr, rts=rts)

    def write(self, data):
        if data != actuator_frame(Command.REQUEST):
            raise ValueError('identification transport permits only the exact request frame')
        super().write(data)


class SerialTransport(_SerialHandle):
    """One explicit serial owner; board role/version are verified by Controller."""
    def __init__(self, port: str, *, dtr: bool = VERIFIED_CONTROL_LINE_DTR,
                 rts: bool = VERIFIED_CONTROL_LINE_RTS):
        if not port:
            raise ValueError('serial_port is required for hardware:=serial')
        super().__init__(port, dtr=dtr, rts=rts)


class SensorTransport(_SerialHandle):
    """Explicit one-board sensor transport; no scanning or shared ownership."""
    def __init__(self, port: str, *, dtr: bool = VERIFIED_CONTROL_LINE_DTR,
                 rts: bool = VERIFIED_CONTROL_LINE_RTS):
        if not port:
            raise ValueError('serial_port is required for an enabled sensor node')
        super().__init__(port, dtr=dtr, rts=rts)


class MockTransport:
    """Wire-level test double, NOT a model of undocumented firmware behavior.

    Responds to info requests and records decoded commands. It does not claim
    to simulate ESC dynamics, watchdog relay behavior, or e-stop recovery.
    """

    def __init__(self, board_id=ACTUATOR_BOARD, version=0):
        self.board_id = board_id
        self.version = version
        self.commands = deque(maxlen=4096)
        self.writes = deque(maxlen=4096)
        self.decoder = Decoder()
        self._rx = bytearray()
        self.is_open = False
        self.fail_reads = False
        self.fail_writes = False
        self.respond = True

    def open(self):
        self.is_open = True

    def read(self, size=4096):
        if not self.is_open or self.fail_reads:
            raise OSError('mock read failure')
        data = bytes(self._rx[:size])
        del self._rx[:size]
        return data

    def write(self, data):
        if not self.is_open or self.fail_writes:
            raise OSError('mock write failure')
        self.writes.append(bytes(data))
        for frame in self.decoder.feed(data):
            self.commands.append(frame)
            if frame.identifier == Command.REQUEST and self.respond:
                self.inject(Frame(0, struct.pack('<BH', self.board_id, self.version)))

    def inject(self, frame: Frame):
        self._rx.extend(encode(frame))

    def close(self):
        self.is_open = False
