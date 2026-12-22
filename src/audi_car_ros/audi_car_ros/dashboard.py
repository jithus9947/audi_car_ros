#!/usr/bin/env python3
"""Local-only Audi dashboard.  It never starts hardware or unlocks propulsion."""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Float32, Int8, Int32, String, UInt32, UInt8

HOST, PORT = '127.0.0.1', int(os.environ.get('AUDI_DASHBOARD_PORT', '8088'))
DEADMAN_S = 0.20
THROTTLE_LIMIT = 20.0   # percent, forward and reverse; the actuator node's own limit wins if lower
STEERING_LIMIT = 100.0  # NORMALIZED percent: +/-100 = controller's verified raw endpoints
# Verified AADC light bits: head 0x01, brake 0x04, left 0x08, right 0x10, reverse 0x20.
VALID_LIGHT_MASK = 0x3D
LIGHT_ACK_S = 0.6           # controller must acknowledge a light request within this


class BusyError(Exception):
    """409 busy: the keyboard, RQT or another dashboard client is driving."""


class RejectedError(Exception):
    """409 controller_rejected: the actuator node refused."""


class LockedError(Exception):
    """423: safety-locked capability (e.g. throttle before stop verification)."""



def _read(path):
    try:
        with open(path) as handle:
            return handle.read().strip()
    except OSError:
        return None


class SystemMetrics:
    """Real host metrics from /proc and sysfs (no sudo). Missing sources -> null."""

    def __init__(self):
        self._cpu = None
        self._cached, self._at = {}, 0.0

    def _cpu_percent(self):
        fields = [int(v) for v in (_read('/proc/stat') or 'cpu 0').splitlines()[0].split()[1:]]
        idle, total = fields[3] + (fields[4] if len(fields) > 4 else 0), sum(fields)
        previous, self._cpu = self._cpu, (idle, total)
        if previous is None or total <= previous[1]:
            return None
        return round(100.0 * (1 - (idle - previous[0]) / (total - previous[1])), 1)

    def get(self):
        now = time.monotonic()
        if now - self._at < 1.0:
            return self._cached
        mem = {}
        for line in (_read('/proc/meminfo') or '').splitlines():
            key, _, value = line.partition(':')
            mem[key] = int(value.split()[0]) // 1024 if value.split() else 0
        temps = {}
        for zone in sorted(Path('/sys/class/thermal').glob('thermal_zone*')):
            kind, milli = _read(zone / 'type'), _read(zone / 'temp')
            if kind and milli and milli.lstrip('-').isdigit():
                temps[kind] = round(int(milli) / 1000.0, 1)
        gpu = _read('/sys/devices/gpu.0/load')  # Jetson: permille
        storage = {}
        for label, path in (('root', '/'), ('home', str(Path.home()))):
            st = os.statvfs(path)
            total, free = st.f_blocks * st.f_frsize, st.f_bavail * st.f_frsize
            storage[label] = {'total_gb': round(total / 1e9, 1), 'free_gb': round(free / 1e9, 2),
                              'used_percent': round(100.0 * (1 - free / total), 1) if total else None}
        load = os.getloadavg()
        self._cached = {
            'cpu_percent': self._cpu_percent(), 'cpu_count': os.cpu_count(),
            'load_avg': [round(v, 2) for v in load],
            'gpu_percent': round(int(gpu) / 10.0, 1) if gpu and gpu.isdigit() else None,
            'ram_mb': {'total': mem.get('MemTotal'), 'available': mem.get('MemAvailable'),
                       'used_percent': round(100.0 * (1 - mem['MemAvailable'] / mem['MemTotal']), 1)
                       if mem.get('MemTotal') and 'MemAvailable' in mem else None},
            'swap_mb': {'total': mem.get('SwapTotal'), 'free': mem.get('SwapFree')},
            'temperature_c': temps, 'storage': storage,
            'uptime_s': int(float((_read('/proc/uptime') or '0').split()[0])),
        }
        self._at = now
        return self._cached


SYSTEM = SystemMetrics()

ULTRASONIC = ('front_left', 'front_center_left', 'front_center',
              'front_center_right', 'front_right', 'rear_right',
              'rear_center_right', 'rear_center', 'rear_center_left',
              'rear_left', 'side_left', 'side_right')
VOLTAGES = ('sensors',
            'sensors_cell1', 'sensors_cell2', 'sensors_cell3',
            'sensors_cell4', 'sensors_cell5', 'sensors_cell6')


class Bridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.data = {
            'server_time': 0.0, 'throttle_locked': True,
            'limits': {'throttle_percent': THROTTLE_LIMIT, 'steering_percent': STEERING_LIMIT,
                       'units': 'throttle: raw actuator %; steering: normalized % '
                                '(+/-100 = verified mechanical endpoints, + = right)'},
            'actuation_state': 'unavailable', 'actuation_reason': '',
            'command_source': 'none', 'diagnostics': [],
            'battery': {},  # 6S system pack only
            'battery_monitoring': {'system': 'live', 'actuator': 'externally_monitored'},
            'ultrasonic_m': {}, 'imu': {},
            'wheel': {'left_tach': None, 'right_tach': None,
                      'left_direction': None, 'right_direction': None,
                      'left_timestamp_us': None, 'right_timestamp_us': None},
            'connection': {'actuation': False, 'battery': False,
                           'ultrasonic': False, 'ego_motion': False},
            'frequency_hz': {'battery': 0.0, 'ultrasonic': 0.0,
                             'imu': 0.0, 'wheel': 0.0},
            'command': {'throttle_percent': 0.0, 'steering_percent': 0.0,
                        'client': None, 'deadman_active': False},
            'camera': {'front': 'detected; streaming not configured',
                       'rear': 'detected; streaming not configured'},
            'lidar': 'deferred: external power/driver not configured',
            'lights': {'mask': None, 'last_result': 'none'},
            'steering': None,
            'speed_mps': {'vehicle': None, 'left': None, 'right': None},
        }
        self._last_rx = {}
        self.last_command = 0.0
        self.node = rclpy.create_node('audi_local_dashboard')
        q = 10
        self.command_pub = self.node.create_publisher(
            Vector3Stamped, '/vehicle_actuation/command_percent', 1)
        self.light_pub = self.node.create_publisher(
            UInt8, '/vehicle_actuation/light_mask', 1)
        self.estop_pub = self.node.create_publisher(
            Bool, '/vehicle_actuation/emergency_stop', 1)
        self.node.create_subscription(  # latched: correct state right after a restart
            String, '/vehicle_actuation/state', self._state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(DiagnosticArray, '/vehicle_actuation/diagnostics',
                                      self._diagnostics, q)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.light_ack = threading.Condition(self.lock)
        self.light_results = 0
        self.node.create_subscription(UInt8, '/vehicle_actuation/light_state',
                                      self._light_state, latched)
        self.node.create_subscription(String, '/vehicle_actuation/light_result',
                                      self._light_result, latched)
        self.node.create_subscription(Imu, '/imu/data_raw', self._imu, q)
        for topic, key in (('/vehicle/measured_speed_mps', 'vehicle'),
                           ('/wheel/left_speed_mps', 'left'), ('/wheel/right_speed_mps', 'right')):
            self.node.create_subscription(
                Float32, topic, lambda msg, key=key: self._speed(key, msg.data), q)
        self._subscriptions()
        self.node.create_timer(0.05, self._deadman_tick)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            while rclpy.ok():
                self.executor.spin_once(timeout_sec=0.1)
        except (ExternalShutdownException, Exception):
            pass

    def _subscriptions(self):
        for name in VOLTAGES:
            self.node.create_subscription(
                Float32, f'/battery/{name}_voltage',
                lambda msg, name=name: self._put('battery', name, msg.data), 10)
        for name in ULTRASONIC:
            self.node.create_subscription(
                Range, f'/ultrasonic/{name}',
                lambda msg, name=name: self._put('ultrasonic_m', name, msg.range), 10)
        for topic, key, typ in (
            ('/wheel/left_tach', 'left_tach', Int32),
            ('/wheel/right_tach', 'right_tach', Int32),
            ('/wheel/left_direction', 'left_direction', Int8),
            ('/wheel/right_direction', 'right_direction', Int8),
            ('/wheel/left_timestamp_us', 'left_timestamp_us', UInt32),
            ('/wheel/right_timestamp_us', 'right_timestamp_us', UInt32)):
            self.node.create_subscription(
                typ, topic, lambda msg, key=key: self._wheel(key, msg.data), 10)

    def _put(self, section, key, value):
        with self.lock:
            self.data[section][key] = value
            kind = section.split('_')[0]
            self.data['connection'][kind] = True
            # One representative physical channel per board avoids treating
            # a multi-channel request burst as a kHz sensor update rate.
            if ((kind == 'battery' and key == 'sensors')
                    or (kind == 'ultrasonic' and key == 'rear_center')):
                self._mark_rate(kind)

    def _wheel(self, key, value):
        if isinstance(value, (bytes, bytearray)):
            value = int.from_bytes(value, byteorder='little',
                                   signed=key.endswith('_direction'))
        with self.lock:
            self.data['wheel'][key] = value
            self.data['connection']['ego_motion'] = True
            if key == 'left_tach':
                self._mark_rate('wheel')

    def _imu(self, msg):
        with self.lock:
            self.data['imu'] = {
                'accel_mps2': [msg.linear_acceleration.x, msg.linear_acceleration.y,
                               msg.linear_acceleration.z],
                'gyro_rps': [msg.angular_velocity.x, msg.angular_velocity.y,
                             msg.angular_velocity.z],
            }
            self.data['connection']['ego_motion'] = True
            self._mark_rate('imu')

    def _mark_rate(self, kind):
        now = time.monotonic()
        previous = self._last_rx.get(kind)
        self._last_rx[kind] = now
        if previous is not None and now > previous:
            current = 1.0 / (now - previous)
            old = self.data['frequency_hz'].get(kind, 0.0)
            self.data['frequency_hz'][kind] = current if old == 0.0 else 0.3 * current + 0.7 * old

    def _state(self, msg):
        with self.lock:
            self.data['actuation_state'] = msg.data
            self.data['connection']['actuation'] = True

    def _speed(self, key, value):
        with self.lock:
            self.data['speed_mps'][key] = round(float(value), 4)
            self._last_rx[f'speed_{key}'] = time.monotonic()

    def _light_state(self, msg):
        with self.lock:
            self.data['lights']['mask'] = msg.data

    def _light_result(self, msg):
        with self.lock:
            self.data['lights']['last_result'] = msg.data
            self.light_results += 1
            self.light_ack.notify_all()

    def _diagnostics(self, msg):
        values = []
        for status in msg.status:
            kv = {item.key: item.value for item in status.values}
            if 'steering_output_percent' in kv:
                def num(key):
                    try:
                        return float(kv[key])
                    except (KeyError, ValueError):
                        return None
                with self.lock:
                    self.data['steering'] = {
                        'output_percent': num('steering_output_percent'),
                        'output_raw_percent': num('steering_output_raw_percent'),
                        'raw_endpoints': kv.get('steering_raw_endpoints'),
                        'angle_est_deg': None if num('steering_angle_est_rad') is None
                        else round(math.degrees(num('steering_angle_est_rad')), 2),
                        'angle_est_rad': num('steering_angle_est_rad'),
                        'calibration_status': kv.get('steering_calibration_status', 'unknown'),
                        'received_monotonic': time.monotonic()}
                    self.data['command_source'] = kv.get('active_command_source', 'none')
                    self.data['actuation_reason'] = kv.get('reason', '')
                    # The actuator node owns the lock; anything but a clear 'False' is locked.
                    self.data['throttle_locked'] = kv.get('throttle_locked') != 'False'
                    self.data['limits']['throttle_percent'] = min(
                        THROTTLE_LIMIT, num('throttle_limit_percent') or THROTTLE_LIMIT)
            if 'actuation' in status.name:
                values.append({'name': status.name, 'level': status.level,
                               'message': status.message,
                               'values': {item.key: item.value for item in status.values}})
        if values:
            with self.lock:
                self.data['diagnostics'] = values

    def _publish(self, throttle=0.0, steering=0.0):
        msg = Vector3Stamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.vector.x, msg.vector.y, msg.vector.z = float(throttle), float(steering), 0.0
        self.command_pub.publish(msg)

    def _deadman_tick(self):
        """Motion needs a renewed request every DEADMAN_S; otherwise one neutral, then silence."""
        with self.lock:
            stale = (self.data['command']['deadman_active']
                     and time.monotonic() - self.last_command > DEADMAN_S)
        if stale:
            self.neutral()

    def _require_ready(self):
        if self.command_pub.get_subscription_count() == 0:
            raise RuntimeError('the actuator node is not running (start it with audi-controller)')
        with self.lock:
            state, reason = self.data['actuation_state'], self.data['actuation_reason']
        if state != 'ready':
            raise RuntimeError(f'the actuator node is {state}' + (f': {reason}' if reason else ''))

    def command(self, payload):
        throttle = float(payload.get('throttle_percent', 0.0))
        steering = float(payload.get('steering_percent', 0.0))
        client = str(payload.get('client', 'browser'))[:32]
        if not all(math.isfinite(x) for x in (throttle, steering)):
            raise ValueError('non-finite command')
        with self.lock:
            limit = self.data['limits']['throttle_percent']
        if abs(throttle) > limit or abs(steering) > STEERING_LIMIT:
            raise ValueError(f'command exceeds limits: throttle ±{limit:g}%, '
                             f'steering ±{STEERING_LIMIT:g}%')
        self._require_ready()
        with self.lock:
            command, source = self.data['command'], self.data['command_source']
            if throttle != 0.0 and self.data['throttle_locked']:
                raise LockedError('nonzero throttle is locked pending physical stop verification')
            if source in ('keyboard', 'manual'):
                raise BusyError(f'{source} control is active and has priority')
            if command['deadman_active'] and command['client'] != client:
                raise BusyError(f'{command["client"]} is driving')
            self.last_command = time.monotonic()
            command.update(throttle_percent=throttle, steering_percent=steering, client=client,
                           deadman_active=(throttle != 0.0 or steering != 0.0))
        self._publish(throttle, steering)

    def neutral(self):
        self._publish()
        with self.lock:
            self.data['command'].update(throttle_percent=0.0, steering_percent=0.0,
                                        client=None, deadman_active=False)

    def light(self, mask):
        """Needs a ready actuator node. Waits for its acknowledgement."""
        if isinstance(mask, bool) or not isinstance(mask, int):
            raise ValueError('mask must be an integer')
        if not 0 <= mask <= 0xFF or mask & ~VALID_LIGHT_MASK:
            raise ValueError('undefined light bits; use head 1, brake 4, left 8, '
                             'right 16, reverse 32 (hazard 24, off 0)')
        self._require_ready()
        with self.lock:
            state = self.data['actuation_state']
            before = self.light_results
        self.light_pub.publish(UInt8(data=mask))
        with self.lock:
            if not self.light_ack.wait_for(lambda: self.light_results != before,
                                           timeout=LIGHT_ACK_S):
                raise RuntimeError(f'no light acknowledgement from the controller within '
                                   f'{LIGHT_ACK_S:.1f} s (controller state {state})')
            result = self.data['lights']['last_result']
        if not result.startswith('OK'):
            raise RejectedError(result)
        return {'light_mask': mask, 'result': result}

    def estop(self):
        """Reports the actuator node's latch, never a physical stop."""
        self.neutral()
        self.estop_pub.publish(Bool(data=True))
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            with self.lock:
                state = self.data['actuation_state']
            if state == 'stopped':
                break
            time.sleep(0.02)
        return {'estop_published': True, 'controller_state': state,
                'controller_latched': state == 'stopped', 'physical_stop_confirmed': False,
                'note': 'host request only; verify the vehicle physically'}

    def snapshot(self):
        with self.lock:
            # Some ROS Python fixed-width integer fields are exposed as bytes
            # on this platform. Preserve their raw unsigned byte values instead
            # of letting a status request fail.
            out = json.loads(json.dumps(
                self.data,
                default=lambda value: list(value)
                if isinstance(value, (bytes, bytearray)) else str(value),
            ))
        out['server_time'] = time.time()
        now = time.monotonic()
        if self.light_pub.get_subscription_count() == 0:  # no controller process
            out['actuation_state'] = 'unavailable'
            out['actuation_reason'], out['command_source'] = '', 'none'
            out['throttle_locked'] = True
            out['connection']['actuation'] = False
            out['steering'] = None
        elif out.get('steering'):
            seen = out['steering'].pop('received_monotonic', None)
            out['steering']['age_s'] = round(now - seen, 3) if seen else None
        out['telemetry_age_s'] = {kind: (round(now - seen, 3) if seen is not None else None)
                                  for kind, seen in ((k, self._last_rx.get(k)) for k in
                                                     ('battery', 'ultrasonic', 'imu', 'wheel',
                                                      'speed_vehicle', 'speed_left', 'speed_right'))}
        out['system'] = SYSTEM.get()
        return out

    def close(self):
        if rclpy.ok():
            try:
                self.neutral()
            except Exception:
                pass
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=1.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass


BRIDGE = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _reply(self, status, body):
        encoded = json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(encoded)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(encoded)

    def _body(self):
        size = int(self.headers.get('Content-Length', '0'))
        return json.loads(self.rfile.read(size) or b'{}')

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/api/status':
            return self._reply(200, BRIDGE.snapshot())
        if path in ('/', '/index.html'):
            page = (Path(__file__).parent / 'web' / 'index.html').read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(page)))
            self.end_headers()
            return self.wfile.write(page)
        self.send_error(404)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._body()
            if not isinstance(body, dict):
                raise ValueError('JSON object body required')
            result = {}
            if path == '/api/command':
                BRIDGE.command(body)
            elif path == '/api/neutral':
                BRIDGE.neutral()
            elif path == '/api/estop':
                result = BRIDGE.estop()
            elif path == '/api/light':
                result = BRIDGE.light(body['mask'])
            else:
                self.send_error(404); return
            self._reply(200, dict(ok=True, **result))
        except BusyError as exc:
            self._reply(409, {'ok': False, 'code': 'busy', 'error': str(exc)})
        except RejectedError as exc:
            self._reply(409, {'ok': False, 'code': 'controller_rejected', 'error': str(exc)})
        except LockedError as exc:
            self._reply(423, {'ok': False, 'code': 'locked', 'error': str(exc)})
        except RuntimeError as exc:
            self._reply(503, {'ok': False, 'code': 'unavailable', 'error': str(exc)})
        except (KeyError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self._reply(400, {'ok': False, 'code': 'bad_request', 'error': str(exc)})


def main():
    global BRIDGE
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    try:
        rclpy.init()
        BRIDGE = Bridge()
        print(f'Audi local dashboard: http://{HOST}:{PORT}', flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if BRIDGE is not None:
            BRIDGE.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
