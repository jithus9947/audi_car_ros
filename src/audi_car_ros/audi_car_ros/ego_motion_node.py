"""Role-6 IMU/wheel-encoder bridge with optional, physically gated speed feedback."""
import collections
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int32, Int8, UInt32

from audi_car_ros.protocol import ArduinoId, SensorId, decode_imu, decode_wheel
from audi_car_ros.sensor_base import SensorNodeBase, spin_node


class EgoMotionNode(SensorNodeBase):
    """Publishes raw legacy measurements; calculated speed is opt-in until verified."""

    def __init__(self):
        super().__init__('ego_motion_node', int(ArduinoId.REAR_IMU_WHEELENC))
        self.declare_parameter('wheel_circumference_m', 0.34)
        self.declare_parameter('tach_counts_per_revolution', 60)
        self.declare_parameter('encoder_speed_enabled', False)
        self.declare_parameter('encoder_filter_enabled', True)
        self.declare_parameter('encoder_filter_constant', 0.3)
        self.declare_parameter('encoder_stale_timeout_s', 0.5)
        # Roll-out 2026-12-16: pushing the car forward reports direction 1 on both wheels.
        self.declare_parameter('forward_direction_value', 1)
        self.declare_parameter('speed_window_s', 0.25)
        self._circumference = float(self.get_parameter('wheel_circumference_m').value)
        self._counts_per_rev = int(self.get_parameter('tach_counts_per_revolution').value)
        self._speed_enabled = bool(self.get_parameter('encoder_speed_enabled').value)
        self._filter_enabled = bool(self.get_parameter('encoder_filter_enabled').value)
        self._filter_alpha = float(self.get_parameter('encoder_filter_constant').value)
        self._stale_timeout = float(self.get_parameter('encoder_stale_timeout_s').value)
        self._forward_value = int(self.get_parameter('forward_direction_value').value)
        self._window_us = int(float(self.get_parameter('speed_window_s').value) * 1_000_000)
        if self._forward_value not in (0, 1) or not 0 < self._window_us <= 2_000_000:
            raise ValueError('forward_direction_value must be 0/1 and speed_window_s in (0, 2]')
        if self._speed_enabled:
            if not math.isfinite(self._circumference) or self._circumference <= 0.0:
                raise ValueError('wheel_circumference_m must be positive when encoder speed is enabled')
            if self._counts_per_rev <= 0:
                raise ValueError('tach_counts_per_revolution must be positive when encoder speed is enabled')
            if not math.isfinite(self._filter_alpha) or not 0.0 < self._filter_alpha <= 1.0:
                raise ValueError('encoder_filter_constant must be in (0, 1]')
            if not math.isfinite(self._stale_timeout) or self._stale_timeout <= 0.0:
                raise ValueError('encoder_stale_timeout_s must be positive')

        self._imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        self._left_tach = self.create_publisher(Int32, '/wheel/left_tach', 10)
        self._right_tach = self.create_publisher(Int32, '/wheel/right_tach', 10)
        self._left_direction = self.create_publisher(Int8, '/wheel/left_direction', 10)
        self._right_direction = self.create_publisher(Int8, '/wheel/right_direction', 10)
        self._left_timestamp = self.create_publisher(UInt32, '/wheel/left_timestamp_us', 10)
        self._right_timestamp = self.create_publisher(UInt32, '/wheel/right_timestamp_us', 10)
        self._left_speed = self.create_publisher(Float32, '/wheel/left_speed_mps', 10)
        self._right_speed = self.create_publisher(Float32, '/wheel/right_speed_mps', 10)
        self._speed = self.create_publisher(Float32, '/vehicle/measured_speed_mps', 10)
        self._diagnostics = self.create_publisher(DiagnosticArray, '/ego_motion_node/diagnostics', 10)
        self._samples = {SensorId.WHEEL_LEFT: None, SensorId.WHEEL_RIGHT: None}
        # Per wheel: unwrapped Arduino time (us) -> signed cumulative counts (+ = vehicle forward).
        self._history = {SensorId.WHEEL_LEFT: collections.deque(), SensorId.WHEEL_RIGHT: collections.deque()}
        self._signed = {SensorId.WHEEL_LEFT: [0, 0], SensorId.WHEEL_RIGHT: [0, 0]}  # [counts, time_us]
        self._wheel_state = {SensorId.WHEEL_LEFT: None, SensorId.WHEEL_RIGHT: None}
        self.create_timer(0.2, self._publish_diagnostics)

    def handle_frame(self, frame):
        if frame.identifier == SensorId.IMU:
            ax, ay, az, gx, gy, gz, *_ = decode_imu(frame.payload)
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax * 9.80665, ay * 9.80665, az * 9.80665
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx * math.pi / 180.0, gy * math.pi / 180.0, gz * math.pi / 180.0
            msg.orientation_covariance[0] = -1.0
            self._imu.publish(msg)
        elif frame.identifier in (SensorId.WHEEL_LEFT, SensorId.WHEEL_RIGHT):
            tach, direction = decode_wheel(frame.payload)
            # Preserve legacy raw tach/direction publishing; speed uses the uint32 value below.
            signed = tach if direction >= 0 else -tach
            if frame.identifier == SensorId.WHEEL_LEFT:
                self._left_tach.publish(Int32(data=signed))
                self._left_direction.publish(Int8(data=direction))
                self._left_timestamp.publish(UInt32(data=frame.timestamp))
            else:
                self._right_tach.publish(Int32(data=signed))
                self._right_direction.publish(Int8(data=direction))
                self._right_timestamp.publish(UInt32(data=frame.timestamp))
            if self._speed_enabled:
                self._update_speed(frame.identifier, tach, direction, frame.timestamp)

    def _update_speed(self, wheel, tach, direction, timestamp_us):
        """Signed speed over a sliding window of Arduino timestamps (no per-sample
        quantization: 1 count = circumference/counts_per_rev)."""
        now = time.monotonic()
        previous = self._samples[wheel]
        self._samples[wheel] = (tach, timestamp_us)
        if direction not in (0, 1):
            self.get_logger().warn(f'ignored {wheel.name} encoder direction {direction}', throttle_duration_sec=5.0)
            return
        if previous is None:
            return
        delta_count = (tach - previous[0]) & 0xFFFFFFFF
        delta_us = (timestamp_us - previous[1]) & 0xFFFFFFFF
        history = self._history[wheel]
        if delta_us == 0 or delta_us > int(self._stale_timeout * 1_000_000) or delta_count > 1000:
            self.get_logger().warn(f'ignored {wheel.name} encoder interval: delta_us={delta_us} '
                                   f'counts={delta_count}; window reset', throttle_duration_sec=5.0)
            history.clear()
            return
        state = self._signed[wheel]
        state[0] += delta_count if direction == self._forward_value else -delta_count
        state[1] += delta_us
        history.append((state[1], state[0]))
        while len(history) > 2 and history[-1][0] - history[1][0] >= self._window_us:
            history.popleft()
        span_us = history[-1][0] - history[0][0]
        if span_us <= 0:
            return
        speed = (history[-1][1] - history[0][1]) * self._circumference / self._counts_per_rev / (span_us / 1_000_000.0)
        old = self._wheel_state[wheel]
        if self._filter_enabled and old is not None:
            speed = old['speed'] + self._filter_alpha * (speed - old['speed'])
        self._wheel_state[wheel] = {'speed': speed, 'direction': direction, 'received': now}
        publisher = self._left_speed if wheel == SensorId.WHEEL_LEFT else self._right_speed
        publisher.publish(Float32(data=float(speed)))
        self._publish_vehicle_speed(now)

    def _publish_vehicle_speed(self, now):
        left = self._wheel_state[SensorId.WHEEL_LEFT]
        right = self._wheel_state[SensorId.WHEEL_RIGHT]
        if left is None or right is None:
            return
        if now - left['received'] > self._stale_timeout or now - right['received'] > self._stale_timeout:
            return
        if left['speed'] * right['speed'] < -0.05 ** 2:  # both clearly moving, opposite ways
            self.get_logger().warn('wheel directions disagree; vehicle measured speed withheld', throttle_duration_sec=5.0)
            return
        self._speed.publish(Float32(data=float((left['speed'] + right['speed']) / 2.0)))

    def _publish_diagnostics(self):
        status = DiagnosticStatus()
        status.name = 'ego_motion_node/encoder_speed'
        status.hardware_id = 'AADC role 6'
        values = [
            KeyValue(key='enabled', value=str(self._speed_enabled).lower()),
            KeyValue(key='wheel_circumference_m', value=str(self._circumference)),
            KeyValue(key='tach_counts_per_revolution', value=str(self._counts_per_rev)),
            KeyValue(key='forward_direction_value', value=str(self._forward_value)),
            KeyValue(key='speed_window_s', value=str(self._window_us / 1e6)),
        ]
        if not self._speed_enabled:
            status.level, status.message = DiagnosticStatus.WARN, 'disabled pending physical encoder verification'
        else:
            now = time.monotonic()
            left, right = self._wheel_state[SensorId.WHEEL_LEFT], self._wheel_state[SensorId.WHEEL_RIGHT]
            fresh = (left is not None and right is not None and
                     now - left['received'] <= self._stale_timeout and now - right['received'] <= self._stale_timeout)
            agree = fresh and left['speed'] * right['speed'] >= -0.05 ** 2
            status.level = DiagnosticStatus.OK if agree else DiagnosticStatus.WARN
            status.message = 'valid' if agree else 'waiting for fresh, agreeing wheel samples'
            if left is not None:
                values.append(KeyValue(key='left_speed_mps', value=str(left['speed'])))
            if right is not None:
                values.append(KeyValue(key='right_speed_mps', value=str(right['speed'])))
        status.values = values
        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        report.status = [status]
        self._diagnostics.publish(report)


def main(args=None):
    spin_node(EgoMotionNode, args)
