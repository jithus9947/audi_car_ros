"""Ackermann actuator node: ROS commands in, AADC role-4 Arduino out.

Ready automatically once the board is identified and neutral initialization is done.
The highest-priority source with a fresh command is written; otherwise neutral. An
overridden source does not resume by itself.
"""
from bisect import bisect_left
import math
import time

from ackermann_msgs.msg import AckermannDrive
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, Vector3, Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger

from audi_car_ros.actuator import Actuator
from audi_car_ros.protocol import VALID_LIGHT_MASK, Command
from audi_car_ros.serial_transport import SerialTransport

# Highest priority first: a person always overrides the autonomous interfaces.
PRIORITY = ('keyboard', 'manual', 'dashboard', 'ackermann', 'cmd_vel')


def select_command(commands, held, now):
    """commands: {source: (throttle, raw steering, deadline)} -> (source, throttle, steering).

    `held` collects sources that kept commanding motion while another one had control. They
    stay out until they go silent or send neutral, so losing the active source gives neutral
    instead of resuming somebody's older motion. A source that timed out with throttle applied
    stays out until it sends neutral: throttle never jumps back after a dropout.
    """
    fresh = [s for s in PRIORITY if s in commands and now < commands[s][2]]
    moving = {s for s in fresh if any(commands[s][:2])}
    lost = {s for s, (throttle, _, deadline) in commands.items() if throttle and now >= deadline}
    held &= moving | lost
    held |= lost
    active = next((s for s in fresh if s not in held), None)
    if active is None:
        return None, 0.0, 0.0
    held |= moving - {active}
    return (active,) + commands[active][:2]


def interpolate(x, xs, ys):
    """Piecewise linear over increasing xs from 0; holds the last measured point, never extrapolates."""
    if x >= xs[-1]:
        return ys[-1]
    i = max(1, bisect_left(xs, x))
    return ys[i - 1] + (x - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1])


class ActuationNode(Node):
    def __init__(self, **kwargs):
        super().__init__('vehicle_actuation', **kwargs)

        def parameter(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.command_timeout = parameter('command_timeout', 0.25)
        self.throttle_locked = parameter('throttle_locked', True)
        self.throttle_limit = parameter('throttle_limit', 20.0)
        self.raw_left = parameter('steering_raw_left', -80.0)
        self.raw_right = parameter('steering_raw_right', 80.0)
        self.wheelbase = parameter('wheelbase_m', 0.360)
        self.steering_status = parameter('steering_calibration_status', 'unknown')
        # Measured magnitudes per side/direction, each starting at zero: (SI values, percent).
        self.steering_tables = {side: self._table(parameter, f'steering_{side}_angle_rad',
                                                  f'steering_{side}_percent')
                                for side in ('left', 'right')}
        self.speed_tables = {way: self._table(parameter, f'{way}_speed_mps',
                                              f'{way}_throttle_percent')
                             for way in ('forward', 'reverse')}
        rate = parameter('control_rate_hz', 40.0)
        startup_neutral = parameter('startup_neutral', 10.0)
        if (not 0 < self.command_timeout <= 0.5 or not 0 < self.throttle_limit <= 100
                or not -100 <= self.raw_left < 0 < self.raw_right <= 100 or self.wheelbase <= 0
                or not 20 <= rate <= 100 or startup_neutral < 10.0):
            raise ValueError('invalid actuation parameter')

        self.actuator = Actuator(
            SerialTransport(parameter('serial_port', '')),
            expected_version=parameter('expected_version', 5), startup_neutral=startup_neutral,
            trace=self._trace if parameter('raw_tx_logging', False) else None)
        self.commands = {}
        self.held = set()  # overridden sources, see select_command
        self.output = (None, 0.0, 0.0)  # source, throttle %, raw steering %
        self._published = {}

        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(AckermannDrive, '/ackermann_cmd', self._on_ackermann, newest)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, newest)
        self.create_subscription(Vector3, '~/manual_percent',
                                 lambda m: self._on_percent('manual', m), newest)
        for topic, source in (('~/teleop_command_percent', 'keyboard'),
                              ('~/command_percent', 'dashboard')):
            self.create_subscription(Vector3Stamped, topic,
                                     lambda m, source=source: self._on_stamped(source, m), newest)
        self.create_subscription(UInt8, '~/light_mask', self._on_lights, 1)
        self.create_subscription(Bool, '~/emergency_stop', self._on_emergency_stop, 1)
        self.create_service(Trigger, '~/stop', self._on_stop_service)
        self._state_pub = self.create_publisher(String, '~/state', latched)
        self._light_pub = self.create_publisher(UInt8, '~/light_state', latched)
        self._light_result_pub = self.create_publisher(String, '~/light_result', latched)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, '~/diagnostics', 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)  # never ROS or wall time
        self.create_timer(1.0 / rate, self._tick, clock=steady)
        self.create_timer(0.2, self._publish_diagnostics, clock=steady)

    @staticmethod
    def _table(parameter, x_name, y_name):
        xs, ys = list(parameter(x_name, [0.0])), list(parameter(y_name, [0.0]))
        if (len(xs) != len(ys) or not all(math.isfinite(v) for v in xs + ys) or xs[0] or ys[0]
                or any(b <= a for a, b in zip(xs, xs[1:])) or any(b <= a for a, b in zip(ys, ys[1:]))
                or ys[-1] > 100):
            raise ValueError(f'{x_name}/{y_name} must start at 0 and increase together')
        return xs, ys

    def _warn(self, text):
        self.get_logger().warning(text, throttle_duration_sec=1.0)

    # ---- command inputs ----------------------------------------------------------
    def _on_ackermann(self, message):
        self._accept_motion('ackermann', message.speed, message.steering_angle)

    def _on_cmd_vel(self, message):
        speed, yaw_rate = message.linear.x, message.angular.z
        if speed == 0.0 and yaw_rate != 0.0:
            return self._warn('cmd_vel ignored: this car cannot turn at zero speed')
        self._accept_motion('cmd_vel', speed,
                            math.atan(self.wheelbase * yaw_rate / speed) if speed else 0.0)

    def _accept_motion(self, source, speed, angle):
        """speed m/s (+forward), bicycle-model steering angle rad (REP-103: +left)."""
        if not (math.isfinite(speed) and math.isfinite(angle)):
            return self._warn(f'{source} ignored: non-finite command')
        angles, percents = self.steering_tables['left' if angle > 0 else 'right']
        if abs(angle) > angles[-1]:
            self._warn(f'{source}: steering limited to the measured {angles[-1]:.3f} rad')
        steering = math.copysign(interpolate(abs(angle), angles, percents), -angle)
        speeds, throttles = self.speed_tables['forward' if speed > 0 else 'reverse']
        if abs(speed) > speeds[-1]:
            self._warn(f'{source}: speed limited to the measured {speeds[-1]:.2f} m/s')
        throttle = math.copysign(interpolate(abs(speed), speeds, throttles), speed)
        self._accept(source, throttle, max(self.raw_left, min(self.raw_right, steering)))

    def _on_percent(self, source, vector, age=0.0):
        """x: throttle %, y: normalized steering % (+right, +/-100 = mechanical endpoints)."""
        throttle, steering = vector.x, vector.y
        if not (math.isfinite(throttle) and abs(throttle) <= self.throttle_limit
                and math.isfinite(steering) and abs(steering) <= 100.0):
            return self._warn(f'{source} ignored: outside throttle +/-{self.throttle_limit:g} %, '
                              'steering +/-100 %')
        self._accept(source, throttle,
                     steering / 100.0 * (self.raw_right if steering > 0 else -self.raw_left), age)

    def _on_stamped(self, source, message):
        stamp = message.header.stamp
        age = self.get_clock().now().nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)
        if not -0.05 <= age < self.command_timeout:
            return self._warn(f'{source} ignored: command is {age:.2f} s old')
        self._on_percent(source, message.vector, max(0.0, age))

    def _accept(self, source, throttle, steering, age=0.0):
        if not self.actuator.ready:
            return
        if throttle and self.throttle_locked:
            self._warn(f'{source}: throttle is LOCKED until physical stopping is verified; '
                       'only steering is applied')
            throttle = 0.0
        throttle = max(-self.throttle_limit, min(self.throttle_limit, throttle))
        self.commands[source] = (throttle + 0.0, steering + 0.0, time.monotonic() + self.command_timeout - age)

    def _on_lights(self, message):
        mask = message.data
        if mask & ~VALID_LIGHT_MASK:
            result = f'REJECTED: undefined light mask 0x{mask:02x}'
        elif not self.actuator.ready:
            result = f'REJECTED: actuator is {self.actuator.status}'
        else:
            self.actuator.lights = mask
            result = f'OK: light mask 0x{mask:02x} applied'
        self._light_result_pub.publish(String(data=result))

    # ---- stop ----------------------------------------------------------------------
    def _on_emergency_stop(self, message):
        if message.data:
            self._stop('emergency stop')

    def _on_stop_service(self, _request, response):
        self._stop('emergency stop (service)')
        response.success = True
        response.message = 'stop sent and latched until restart; physical stop is NOT confirmed'
        return response

    def _stop(self, reason):
        self.actuator.stop(reason)
        self._tick()

    # ---- output ----------------------------------------------------------------------
    def _tick(self):
        self.output = select_command(self.commands, self.held, time.monotonic())
        waiting = sorted(s for s in self.held if time.monotonic() < self.commands[s][2])
        if waiting:
            self._warn(f'{", ".join(waiting)} held after a dropout or override: release the '
                       'keys / send neutral before it can drive again')
        self.actuator.tick(*self.output[1:])
        if not self.actuator.ready:
            self.commands.clear()
            self.output = (None, 0.0, 0.0)
        if self._changed('state', self.actuator.status):
            self._publish_diagnostics()  # reason first, then the state change
            self._state_pub.publish(String(data=self.actuator.status))
            log = self.get_logger()
            if self.actuator.stop_reason:
                log.error(f'stopped: {self.actuator.stop_reason}; restart the node to recover')
            else:
                log.info(self.actuator.status)
        if self._changed('lights', self.actuator.lights):
            self._light_pub.publish(UInt8(data=self.actuator.lights))

    def _changed(self, key, value):
        changed = self._published.get(key) != value
        self._published[key] = value
        return changed

    def _trace(self, commands):
        for command in commands:
            if command[0] in (Command.THROTTLE, Command.EMERGENCY_STOP):
                self.get_logger().info(f'TX {command[0].name} {command[1]} (host write only)')

    def _estimated_angle(self, raw):
        """Raw steering % -> estimated angle (rad, +left); None beyond the measured range."""
        angles, percents = self.steering_tables['right' if raw > 0 else 'left']
        if abs(raw) > percents[-1]:
            return None
        return math.copysign(interpolate(abs(raw), percents, angles), -raw) if raw else 0.0

    def _publish_diagnostics(self):
        actuator, (source, throttle, raw) = self.actuator, self.output
        angle = self._estimated_angle(raw)
        level = {'ready': DiagnosticStatus.OK, 'starting': DiagnosticStatus.WARN,
                 'stopped': DiagnosticStatus.ERROR}[actuator.status]
        values = {
            'reason': actuator.stop_reason or '',
            'active_command_source': source or 'none',
            'held_sources': ','.join(sorted(self.held)),
            'throttle_locked': self.throttle_locked,
            'throttle_limit_percent': self.throttle_limit,
            'throttle_output_percent': round(throttle, 2),
            'steering_output_percent': round(
                100.0 * raw / (self.raw_right if raw > 0 else -self.raw_left), 2),
            'steering_output_raw_percent': round(raw, 2),
            'steering_raw_endpoints': f'{self.raw_left:g}/{self.raw_right:g}',
            'steering_angle_est_rad': 'unavailable' if angle is None else round(angle, 4),
            'steering_calibration_status': self.steering_status,
            'speed_calibrated': all(len(t[0]) > 1 for t in self.speed_tables.values()),
            'firmware_version': actuator.version,
            'malformed_frames': actuator.decoder.errors,
        }
        status = DiagnosticStatus(
            level=level, name='vehicle_actuation', hardware_id='AADC-board-4',
            message=actuator.stop_reason or actuator.status,
            values=[KeyValue(key=key, value=str(value)) for key, value in values.items()])
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ActuationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.actuator.stop('node shutdown')  # neutral first, whatever happens next
        try:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass
