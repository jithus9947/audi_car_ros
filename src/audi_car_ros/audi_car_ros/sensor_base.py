"""Explicit-port, role-gated base for non-actuator AADC sensor boards."""
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node

from audi_car_ros.protocol import ACTUATOR_BOARD, ArduinoId, Command, Decoder, actuator_frame, parse_info
from audi_car_ros.serial_transport import SensorTransport


class SensorNodeBase(Node):
    """One node owns one configured serial path; no discovery/scanning is allowed."""
    def __init__(self, node_name, default_role, **kwargs):
        super().__init__(node_name, **kwargs)
        def param(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
        self.enabled = param('enabled', False)
        self.port = param('serial_port', '')
        self.expected_role = param('expected_role', default_role)
        self.boot_wait = param('boot_wait', 2.0)
        self.handshake_timeout = param('handshake_timeout', 5.0)
        self.request_period = param('request_period', 0.5)
        self.frame_id = param('frame_id', 'base_link')
        self._transport = None
        self._decoder = Decoder()
        self._verified = False
        self._started = time.monotonic()
        self._identifying_since = None
        self._next_request = self._started
        if not self.enabled:
            self.get_logger().info('disabled: no serial port will be opened')
            return
        if not self.port:
            raise ValueError('enabled sensor node requires explicit serial_port')
        known_sensor_roles = {int(ArduinoId.FRONT_US), int(ArduinoId.FRONT_IMU),
                              int(ArduinoId.CENTER_MEASUREMENT), int(ArduinoId.REAR_US),
                              int(ArduinoId.REAR_IMU_WHEELENC), int(ArduinoId.TOP_RIGHT_OF_WAY)}
        if self.expected_role == ACTUATOR_BOARD:
            raise ValueError('sensor nodes are forbidden from opening actuator role 4')
        if self.expected_role not in known_sensor_roles:
            raise ValueError('enabled sensor node requires a physically confirmed non-actuator expected_role')
        self._transport = SensorTransport(self.port)
        self._transport.open()
        self.create_timer(0.02, self._tick)

    def _tick(self):
        now = time.monotonic()
        try:
            if not self._verified:
                if now - self._started < self.boot_wait:
                    return
                if self._identifying_since is None:
                    self._identifying_since = now
                    self.get_logger().info(f'identifying expected AADC role {self.expected_role}')
                if now - self._identifying_since >= self.handshake_timeout:
                    raise OSError('board identification timed out')
            for frame in self._decoder.feed(self._transport.read()):
                if frame.identifier == 0:
                    role, version = parse_info(frame)
                    if role != self.expected_role:
                        raise OSError(f'wrong board role {role}; expected {self.expected_role}')
                    if not self._verified:
                        self._verified = True
                        self.get_logger().info(f'connected role {role}, firmware {version}')
                elif self._verified:
                    self.handle_frame(frame)
            if now >= self._next_request:
                self._transport.write(actuator_frame(Command.REQUEST))
                self._next_request = now + self.request_period
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'sensor link closed: {exc}')
            self._close()

    def handle_frame(self, frame):
        raise NotImplementedError

    def _close(self):
        if self._transport is not None:
            self._transport.close()
            self._transport = None

    def destroy_node(self):
        self._close()
        return super().destroy_node()


def spin_node(node_type, args=None):
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
