"""One-shot, request-only identification; never scans or sends actuator frames."""
from __future__ import annotations  # Python 3.8 (Jetson/Foxy) support
import math
import time
from dataclasses import dataclass
from typing import Callable

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from audi_car_ros.serial_transport import (
    IdentificationTransport, MockTransport,
)
from audi_car_ros.protocol import ACTUATOR_BOARD, Command, Decoder, actuator_frame, parse_info, parse_error


@dataclass
class IdentificationStats:
    tx_frames: int = 0
    tx_bytes: int = 0
    rx_bytes: int = 0
    decoded_frames: int = 0
    malformed_frames: int = 0


def identify(transport, boot_wait=2.0, timeout=5.0, *, expected_role=ACTUATOR_BOARD,
             clock=time.monotonic, sleep=time.sleep,
             stats: IdentificationStats | None = None,
             trace: Callable[[str, bytes], None] | None = None):
    """Return the actual (role, version), closing on every exit including open failure.

    Transport reads must be nonblocking and writes bounded (SerialTransport).
    Bad framing/checksums are discarded; malformed typed replies/wrong roles abort.
    """
    for value, lower in ((boot_wait, 0.0), (timeout, 0.001)):
        if not math.isfinite(value) or not lower <= value <= 30.0:
            raise ValueError('boot wait/timeout must be finite and bounded to 30 seconds')
    if not isinstance(expected_role, int) or not 0 <= expected_role <= 7:
        raise ValueError('expected_role must be 0 (accept any role) or a valid AADC role 1..7')
    decoder = Decoder()
    if stats is None:
        stats = IdentificationStats()
    try:
        transport.open()
        sleep(boot_wait)
        deadline = clock() + timeout
        next_request = clock()
        while clock() < deadline:
            if clock() >= next_request:
                request = actuator_frame(Command.REQUEST)
                transport.write(request)
                stats.tx_frames += 1
                stats.tx_bytes += len(request)
                if trace is not None:
                    trace('TX', request)
                next_request = clock() + 0.5
            received = transport.read()
            stats.rx_bytes += len(received)
            if received and trace is not None:
                trace('RX', received)
            frames = decoder.feed(received)
            stats.decoded_frames += len(frames)
            stats.malformed_frames = decoder.errors
            for frame in frames:
                if frame.identifier == 1:
                    raise ValueError(f'board error {parse_error(frame)}')
                if frame.identifier == 0:
                    role, version = parse_info(frame)
                    if not 1 <= role <= 7:
                        raise ValueError(f'invalid board role {role}; expected a valid AADC role 1..7')
                    if expected_role and role != expected_role:
                        raise ValueError(f'wrong board role {role}; expected {expected_role}')
                    return role, version
            sleep(min(0.01, max(0.0, deadline - clock())))
        raise TimeoutError(
            f'no validated board-{expected_role if expected_role else "any"} reply; '
            f'tx_frames={stats.tx_frames} tx_bytes={stats.tx_bytes} '
            f'rx_bytes={stats.rx_bytes} decoded_frames={stats.decoded_frames} '
            f'malformed frames={stats.malformed_frames}'
        )
    finally:
        transport.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Node('arduino_identification')
        def param(name, default):
            return node.declare_parameter(name, default,
                ParameterDescriptor(read_only=True)).value
        mode = param('hardware', 'mock')
        port = param('serial_port', '')
        boot_wait = param('boot_wait', 2.0)
        timeout = param('timeout_sec', 5.0)
        dtr = param('dtr', False)
        rts = param('rts', False)
        raw_hex_logging = param('raw_hex_logging', False)
        expected_role = param('expected_role', ACTUATOR_BOARD)
        if mode not in ('mock', 'serial'):
            raise ValueError('hardware must be mock or serial')
        if not isinstance(dtr, bool) or not isinstance(rts, bool) or not isinstance(raw_hex_logging, bool):
            raise ValueError('dtr, rts and raw_hex_logging must be booleans')
        transport = (MockTransport() if mode == 'mock'
                     else IdentificationTransport(port, dtr=dtr, rts=rts))
        stats = IdentificationStats()
        def trace(direction, data):
            if raw_hex_logging:
                node.get_logger().info(f"{direction} {len(data)} bytes: {data.hex(' ')}")
        role, version = identify(transport, boot_wait, timeout, expected_role=expected_role, stats=stats, trace=trace)
        node.get_logger().info(
            f'hardware={mode} port={port!r} expected_role={expected_role} dtr={dtr} rts={rts} '
            f'board_role={role} firmware_version={version}; '
            f'tx_frames={stats.tx_frames} tx_bytes={stats.tx_bytes} '
            f'rx_bytes={stats.rx_bytes} decoded_frames={stats.decoded_frames} '
            f'malformed_frames={stats.malformed_frames}; '
            'identification only, NOT physical safety verification')
    except (OSError, ValueError, TimeoutError) as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        raise SystemExit(1) from exc
    except KeyboardInterrupt:
        raise SystemExit(130)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
