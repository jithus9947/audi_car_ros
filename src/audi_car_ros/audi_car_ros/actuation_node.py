"""Authoritative ROS 2 Jazzy actuation-node implementation."""


import math

import rclpy
from ackermann_msgs.msg import AckermannDrive
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, Vector3, Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import SetBool, Trigger

from audi_car_ros.controller import Controller, Settings, State
from audi_car_ros.serial_transport import (
    MockTransport, SerialTransport,
)


class ActuationNode(Node):
    def __init__(self, **kwargs):
        super().__init__('audi_car_ros', **kwargs)

        def parameter(name, default):
            return self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)
            ).value

        hardware = parameter('hardware', 'mock')
        port = parameter('serial_port', '')
        rate = parameter('control_rate_hz', 40.0)
        raw_tx_logging = parameter('raw_tx_logging', False)
        self._ackermann_enabled = parameter('ackermann_enabled', True)
        self._cmd_vel_enabled = parameter('cmd_vel_enabled', True)
        self._nominal_max_speed_mps = parameter('nominal_max_speed_mps', 16.666667)
        self._nominal_max_steering_angle_rad = parameter(
            'nominal_max_steering_angle_rad', 0.436332)
        self._wheelbase_m = parameter('wheelbase_m', 0.0)
        self._front_track_m = parameter('front_track_m', 0.0)
        # Gate for angle-based (Ackermann/cmd_vel) steering until the tables are validated.
        self._steering_angle_enabled = parameter('steering_angle_enabled', False)
        self._steering_calibration_status = parameter('steering_calibration_status', 'uncalibrated')
        self._longitudinal_speed_enabled = parameter(
            'longitudinal_speed_enabled', False)
        self._forward_speed_mps = tuple(parameter('forward_speed_mps', [0.0]))
        self._forward_throttle_percent = tuple(
            parameter('forward_throttle_percent', [0.0]))
        self._reverse_speed_mps = tuple(parameter('reverse_speed_mps', [0.0]))
        self._reverse_throttle_percent = tuple(
            parameter('reverse_throttle_percent', [0.0]))
        # Measured road-wheel angle (rad, magnitude) vs steering percent (magnitude), per side.
        # REP-103: +steering_angle = LEFT; this vehicle: +percent = RIGHT. Empty = uncalibrated.
        self._steer_tables = {
            side: (tuple(parameter(f'steering_{side}_angle_rad', [0.0])),
                   tuple(parameter(f'steering_{side}_percent', [0.0])))
            for side in ('left', 'right')}
        settings = Settings(**{
            name: parameter(name, default)
            for name, default in vars(Settings()).items()
        })
        if hardware not in ('mock', 'serial'):
            raise ValueError('hardware must be mock or serial')
        if not all(isinstance(value, bool) for value in (
                raw_tx_logging, self._ackermann_enabled, self._cmd_vel_enabled,
                self._longitudinal_speed_enabled)):
            raise ValueError('actuation enable parameters must be booleans')
        if (not all(math.isfinite(value) for value in (
                self._nominal_max_speed_mps, self._nominal_max_steering_angle_rad,
                self._wheelbase_m))
                or self._nominal_max_speed_mps <= 0.0
                or self._nominal_max_steering_angle_rad <= 0.0
                or self._wheelbase_m < 0.0):
            raise ValueError('nominal limits must be positive and wheelbase_m non-negative')
        self._validate_speed_curve(
            'forward', self._forward_speed_mps, self._forward_throttle_percent, settings)
        self._validate_speed_curve(
            'reverse', self._reverse_speed_mps, self._reverse_throttle_percent, settings)
        for side, (angles, percents) in self._steer_tables.items():
            if (len(angles) != len(percents) or angles[0] != 0.0 or percents[0] != 0.0
                    or any(not math.isfinite(v) for v in angles + percents)
                    or any(b <= a for a, b in zip(angles, angles[1:]))
                    or any(b <= a for a, b in zip(percents, percents[1:]))
                    or percents[-1] > 100.0 or angles[-1] > 1.0):
                raise ValueError(f'steering_{side} calibration must start at [0 rad, 0 raw %], '
                                 'increase strictly, and stay within raw 100 %')
        if self._longitudinal_speed_enabled and (
                len(self._forward_speed_mps) < 2 or len(self._reverse_speed_mps) < 2):
            raise ValueError('enabled longitudinal speed control requires calibrated forward and reverse tables')
        if not math.isfinite(rate) or not 20.0 <= rate <= 100.0:
            raise ValueError('control_rate_hz must be between 20 and 100')
        if 1.0 / rate >= settings.max_tick_gap:
            raise ValueError('timer period must be shorter than max_tick_gap')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('actuation requires wall-clock ROS stamps, not use_sim_time')
        if hardware == 'serial' and settings.startup_neutral < 10.0:
            raise ValueError('serial operation requires at least 10 seconds startup neutral')
        self.add_on_set_parameters_callback(
            lambda _: SetParametersResult(
                successful=False, reason='restart required to change actuation parameters'
            )
        )
        self.hardware_mode = hardware
        self.settings = settings
        # Safe mock launches should model the configured identity pin.  Explicit
        # MockTransport(version=...) tests can still exercise version mismatch.
        self.transport = (MockTransport(version=(settings.expected_version
                          if settings.expected_version != -1 else 0))
                          if hardware == 'mock' else SerialTransport(port))
        def tx_trace(command, frame):
            self.get_logger().warning(
                f'TX {command.name} {len(frame)} bytes: {frame.hex(" ")} '
                '(host write only; not physical actuator feedback)'
            )
        self.controller = Controller(
            self.transport, settings, tx_trace=tx_trace if raw_tx_logging else None
        )
        command_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Vector3Stamped, '~/command_percent',
            lambda message: self._command(message, source='dashboard_command_percent'),
            command_qos,
        )
        self.create_subscription(
            Vector3Stamped, '~/teleop_command_percent',
            lambda message: self._command(message, source='teleop_command_percent'),
            command_qos,
        )
        self.create_subscription(Vector3, '~/manual_percent', self._manual_percent, command_qos)
        self.create_subscription(AckermannDrive, '/ackermann_cmd', self._ackermann, command_qos)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel, command_qos)
        self.create_subscription(UInt8, '~/light_mask', self._lights, 1)
        self.create_subscription(Bool, '~/emergency_stop', self._stop_message, 1)
        self.create_service(SetBool, '~/arm', self._arm)
        self.create_service(Trigger, '~/stop', self._stop_service)
        self.create_service(Trigger, '~/reset_fault', self._reset_fault)
        self._state_pub = self.create_publisher(String, '~/state', status_qos)
        self._diagnostic_pub = self.create_publisher(DiagnosticArray, '~/diagnostics', 10)
        # Light acknowledgement: mask the controller is actually writing every tick
        # (host write, not lamp feedback), and the outcome text of each request.
        self._light_state_pub = self.create_publisher(UInt8, '~/light_state', status_qos)
        self._light_result_pub = self.create_publisher(String, '~/light_result', status_qos)
        self._last_lights = None
        # Never drive safety timers from ROS simulation time or a jumping wall clock.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(1.0 / rate, self._tick, clock=self._steady_clock)
        self._status_timer = self.create_timer(0.5, self._status, clock=self._steady_clock)
        self._last_state = None
        self._active_source = None
        self._source_deadline = 0.0
        self._last_rejection_log = {}
        self.get_logger().info(
            f'Hardware={hardware}; Ackermann/cmd_vel steering and guarded percentage control; '
            'explicit arming required'
        )
        if hardware == 'serial':
            self.get_logger().warning(
                'Physical safety and firmware behavior require bench verification. '
                'Host e-stop is not a safety-rated stop.'
            )
        self._status()

    def _source_permitted(self, source):
        """Serialize fresh command sources; controller timeout remains authoritative."""
        now = self._steady_clock.now().nanoseconds / 1e9
        if self._active_source is not None and now >= self._source_deadline:
            self._active_source = None
        if self._active_source not in (None, source):
            # Strictly exclusive: no source (keyboard included) can take over while the
            # active operator keeps publishing; the dashboard lease governs its own clients.
            self._reject(f'owner-{source}',
                         f'ignoring {source}; active command source is {self._active_source}')
            return False
        return True

    def _accept(self, source, throttle, steering, source_age=0.0):
        if getattr(self.settings, 'steering_endpoint_calibration', False) and (
                source != 'manual_percent' or throttle != 0.0):
            # Supervised endpoint test: only the steering helper/RQT, never throttle.
            self._reject('endpoint-cal', f'endpoint calibration mode: rejecting {source} '
                         f'(only manual_percent with zero throttle)')
            return False
        if not self._source_permitted(source):
            return False
        accepted = self.controller.accept_command(
            throttle, steering, source_age=source_age
        )
        if accepted:
            self._active_source = source
            self._source_deadline = (
                self._steady_clock.now().nanoseconds / 1e9
                + self.settings.command_timeout - source_age
            )
        return accepted

    def _command(self, message, source='command_percent'):
        # Headers prevent stale queued samples from refreshing the monotonic
        # receipt watchdog. Publishers must share a synchronized wall clock.
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if (stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or stamp_ns == 0
                or age < -0.05 or age >= self.settings.command_timeout):
            self.controller.fault('invalid, future or stale command timestamp', recoverable=True)
        elif message.vector.z != 0.0:
            self.controller.fault(
                'command_percent vector.z is reserved and must be zero', recoverable=True
            )
        else:
            self._accept(source, message.vector.x, message.vector.y, max(0.0, age))
        self._publish_transition()

    @staticmethod
    def _validate_speed_curve(name, speeds, throttles, settings):
        if len(speeds) != len(throttles) or not speeds:
            raise ValueError(f'{name} speed and throttle tables must have matching entries')
        if (speeds[0] != 0.0 or throttles[0] != 0.0
                or any(not math.isfinite(value) or value < 0.0 for value in speeds)
                or any(not math.isfinite(value) or value < 0.0
                       or value > settings.throttle_limit for value in throttles)
                or any(right <= left for left, right in zip(speeds, speeds[1:]))):
            raise ValueError(
                f'{name} calibration must start at [0.0 m/s, 0.0 %], increase in speed, '
                'and remain within throttle_limit'
            )

    def _reject(self, key, text):
        """Rate-limit repeated rejected publisher samples without changing safety state."""
        now = self._steady_clock.now().nanoseconds / 1e9
        if now - self._last_rejection_log.get(key, float('-inf')) >= 1.0:
            self._last_rejection_log[key] = now
            self.get_logger().error(text)

    def _steering_percent(self, angle):
        """REP-103 angle (rad, +left) -> NORMALIZED steering (+right): measured raw table,
        then the verified raw endpoints; saturates at the calibrated maximum/endpoint."""
        raw = self._steering_raw_percent(angle)
        if raw is None:
            return None
        normalized = self.controller.steering_normalized(raw)
        if normalized is None:
            self._reject('steer-endpoint', f'raw steering {raw:.1f}% beyond verified endpoint; saturated')
            normalized = 100.0 if raw > 0 else -100.0
        return normalized

    def _steering_raw_percent(self, angle):
        """REP-103 road-wheel angle (rad, +left) -> raw Arduino percent (+right)."""
        if not math.isfinite(angle):
            self.controller.fault('non-finite steering angle', recoverable=True)
            return None
        if angle == 0.0:
            return 0.0
        if not self._steering_angle_enabled:
            self._reject('steer-gated', 'rejecting nonzero steering angle: steering_angle_enabled '
                         'is false until the steering calibration is validated')
            return None
        side, sign = ('left', -1.0) if angle > 0.0 else ('right', 1.0)
        angles, percents = self._steer_tables[side]
        if len(angles) < 2:
            self._reject('steer-uncalibrated', f'rejecting {side} steering angle: '
                         f'steering_{side}_angle_rad/percent not yet measured')
            return None
        magnitude = abs(angle)
        if magnitude >= angles[-1]:
            if magnitude > angles[-1]:
                self._reject('steer-saturated', f'{side} steering angle {magnitude:.3f} rad '
                             f'saturated at calibrated {angles[-1]:.3f} rad')
            return sign * percents[-1]
        for index in range(1, len(angles)):
            if magnitude <= angles[index]:
                fraction = (magnitude - angles[index - 1]) / (angles[index] - angles[index - 1])
                return sign * (percents[index - 1]
                               + fraction * (percents[index] - percents[index - 1]))
        return 0.0

    def _estimated_angle(self, percent):
        """Vehicle percent (+right) -> estimated bicycle angle (rad, +left); piecewise
        linear (monotonic) on the measured tables, no extrapolation (None outside)."""
        if percent == 0.0:
            return 0.0
        side, sign = ('right', -1.0) if percent > 0.0 else ('left', 1.0)
        angles, percents = self._steer_tables[side]
        magnitude = abs(percent)
        if len(angles) < 2 or magnitude > percents[-1]:
            return None
        for index in range(1, len(percents)):
            if magnitude <= percents[index]:
                fraction = (magnitude - percents[index - 1]) / (percents[index] - percents[index - 1])
                return sign * (angles[index - 1] + fraction * (angles[index] - angles[index - 1]))
        return None

    def _longitudinal_throttle(self, speed):
        """Map signed m/s to signed percentage using explicit directional tables."""
        if speed == 0.0:
            return 0.0
        if not self._longitudinal_speed_enabled:
            self._reject(
                'speed-gated', 'rejecting nonzero speed: stopping verification and '
                'measured speed-to-throttle calibration are required'
            )
            return None
        speeds, throttles = (
            (self._forward_speed_mps, self._forward_throttle_percent)
            if speed > 0.0 else (self._reverse_speed_mps, self._reverse_throttle_percent)
        )
        magnitude = abs(speed)
        if magnitude > speeds[-1]:
            self._reject(
                'speed-out-of-range',
                f'rejecting speed {speed:.3f} m/s outside calibrated '
                f'{"forward" if speed > 0.0 else "reverse"} range 0..{speeds[-1]:.3f} m/s'
            )
            return None
        for index, upper_speed in enumerate(speeds[1:], start=1):
            if magnitude <= upper_speed:
                lower_speed = speeds[index - 1]
                fraction = (magnitude - lower_speed) / (upper_speed - lower_speed)
                percent = throttles[index - 1] + fraction * (
                    throttles[index] - throttles[index - 1]
                )
                return percent if speed > 0.0 else -percent
        return 0.0  # unreachable after validated range; preserves neutral fail-safe.

    def _accept_speed_command(self, source, speed, steering_angle):
        steering = self._steering_percent(steering_angle)
        throttle = self._longitudinal_throttle(speed)
        if steering is not None and throttle is not None:
            self._accept(source, throttle, steering)

    def _ackermann(self, message):
        if not self._ackermann_enabled:
            return
        if not math.isfinite(message.speed) or not math.isfinite(message.steering_angle):
            self.controller.fault('non-finite Ackermann command', recoverable=True)
        else:
            self._accept_speed_command(
                'ackermann_cmd', message.speed, message.steering_angle
            )
        self._publish_transition()

    def _cmd_vel(self, message):
        if not self._cmd_vel_enabled:
            return
        if not math.isfinite(message.linear.x) or not math.isfinite(message.angular.z):
            self.controller.fault('non-finite cmd_vel command', recoverable=True)
        elif message.linear.x == 0.0:
            if message.angular.z == 0.0:
                self._accept('cmd_vel', 0.0, 0.0)
            else:
                self._reject(
                    'cmd-vel-stationary-yaw',
                    'rejecting cmd_vel angular.z at zero speed; use /ackermann_cmd '
                    'for stationary steering'
                )
        elif self._wheelbase_m <= 0.0:
            self._reject(
                'wheelbase-required', 'rejecting cmd_vel: wheelbase_m must be measured '
                'and configured before Ackermann conversion'
            )
        else:
            steering_angle = math.atan(
                self._wheelbase_m * message.angular.z / message.linear.x
            )
            self._accept_speed_command('cmd_vel', message.linear.x, steering_angle)
        self._publish_transition()

    def _manual_percent(self, message):
        # RQT Publisher handles Vector3 conveniently but does not reliably populate
        # Vector3Stamped headers. Stamp receipt locally, then use the same strict
        # percentage validation, limits, arming, and command-timeout path.
        stamped = Vector3Stamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.vector = message
        self._command(stamped, source='manual_percent')

    def _lights(self, message):
        ok, reason = self.controller.set_lights(message.data)
        self._light_result_pub.publish(String(data=('OK: ' if ok else 'REJECTED: ') + reason))
        if not ok:
            self.get_logger().warning(f'light request 0x{message.data:02x} rejected: {reason}')
        self._publish_transition()

    def _publish_lights(self):
        if self._last_lights != self.controller.lights:
            self._last_lights = self.controller.lights
            self._light_state_pub.publish(UInt8(data=self.controller.lights))

    def _stop_message(self, message):
        if message.data:
            self.controller.fault('operator emergency stop (latched until restart)')
            self._publish_transition()
        # False deliberately does not release a latched e-stop.

    def _arm(self, request, response):
        response.success, response.message = self.controller.arm(request.data)
        self._publish_transition()
        return response

    def _stop_service(self, request, response):
        self.controller.fault('operator stop service (latched until restart)')
        self._publish_transition()
        response.success = True
        response.message = 'host stop latched; physical stop is not acknowledged by firmware'
        return response

    def _reset_fault(self, request, response):
        response.success, response.message = self.controller.reset_fault()
        self._active_source = None
        self._source_deadline = 0.0
        self._publish_transition()
        return response

    def _tick(self):
        self.controller.tick()
        if (self._active_source is not None
                and self._steady_clock.now().nanoseconds / 1e9 >= self._source_deadline):
            self._active_source = None
        self._publish_transition()

    def _publish_transition(self):
        self._publish_lights()
        if self._last_state != self.controller.state:
            self._last_state = self.controller.state
            text = f'{self.controller.state.value}: {self.controller.reason}'
            self._state_pub.publish(String(data=self.controller.state.value))
            if self.controller.state == State.FAULT:
                self.get_logger().error(text)
            else:
                self.get_logger().info(text)

    def _status(self):
        self._publish_transition()
        controller = self.controller
        raw_output = controller.steering_raw(controller.output_steering_percent)
        status = DiagnosticStatus(
            name=f'{self.get_namespace().rstrip("/")}/{self.get_name()}/actuation',  # Foxy-compatible FQN
            hardware_id=f'{self.hardware_mode}:AADC-board-4',
            level=(DiagnosticStatus.ERROR if controller.state == State.FAULT
                   else DiagnosticStatus.OK if controller.state == State.ARMED
                   else DiagnosticStatus.WARN),
            message=f'{controller.state.value}: {controller.reason}',
            values=[KeyValue(key=key, value=str(value)) for key, value in {
                'hardware_mode': self.hardware_mode,
                'board_verified': controller.verified,
                'firmware_version': controller.version,
                'tx_frames': controller.tx_frames,
                'rx_frames': controller.rx_frames,
                'malformed_frames': controller.decoder.errors,
                'ackermann_enabled': self._ackermann_enabled,
                'cmd_vel_enabled': self._cmd_vel_enabled,
                'active_command_source': self._active_source or 'none',
                'light_mask': f'0x{controller.lights:02x}',
                'fault_resettable': controller.state == State.FAULT
                                    and controller._fault_recoverable,
                'nominal_max_speed_mps': self._nominal_max_speed_mps,
                'nominal_max_steering_angle_rad': self._nominal_max_steering_angle_rad,
                'wheelbase_m': self._wheelbase_m,
                'longitudinal_speed_enabled': self._longitudinal_speed_enabled,
                'steering_calibration_points': {k: len(v[0]) for k, v in self._steer_tables.items()},
                'steering_angle_enabled': self._steering_angle_enabled,
                'steering_calibration_status': self._steering_calibration_status,
                'steering_output_percent': round(controller.output_steering_percent, 3),
                'steering_output_raw_percent': round(raw_output, 3),
                'steering_raw_endpoints': f'{self.settings.steering_raw_left:g}/{self.settings.steering_raw_center:g}/{self.settings.steering_raw_right:g}',
                'steering_endpoint_calibration': self.settings.steering_endpoint_calibration,
                'steering_angle_est_rad': _fmt(self._estimated_angle(raw_output), 4),
                'steering_angle_est_deg': _fmt(self._estimated_angle(raw_output), 2, True),
                'front_track_m': self._front_track_m,
                'forward_calibration_points': len(self._forward_speed_mps),
                'reverse_calibration_points': len(self._reverse_speed_mps),
                'physical_actuator_feedback': 'unavailable; writes are NOT acknowledgments',
            }.items()],
        )
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostic_pub.publish(message)

    def destroy_node(self):
        if hasattr(self, 'controller'):
            self.controller.close()
        return super().destroy_node()


def _fmt(angle, digits, degrees=False):
    if angle is None:
        return 'unavailable'
    return str(round(math.degrees(angle) if degrees else angle, digits))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ActuationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch can deliver a follow-up interrupt while DDS entities are being
        # torn down.  The controller has already latched its shutdown policy;
        # do not turn an otherwise clean Ctrl-C exit into a traceback.
        try:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass
