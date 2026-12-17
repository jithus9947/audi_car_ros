"""Safety logic of the actuator node, dashboard-independent; no hardware is opened."""
import math
from pathlib import Path
from types import SimpleNamespace

import yaml

from audi_car_ros.actuation_node import ActuationNode, interpolate, select_command
from audi_car_ros.actuator import Actuator
from audi_car_ros.protocol import Command, percent_to_servo
from audi_car_ros.serial_transport import MockTransport
from audi_car_ros.teleop_node import KeyControls, TeleopNode

LEFT = ([0.0, 0.0946, 0.1584, 0.2226, 0.2762], [0.0, 10.0, 20.0, 30.0, 40.0])
RIGHT = ([0.0, 0.0681, 0.1420, 0.1755, 0.2222], [0.0, 10.0, 20.0, 30.0, 40.0])


def make_actuator():
    now, transport = [0.0], MockTransport(version=5)
    actuator = Actuator(transport, expected_version=5, boot_wait=2.0, startup_neutral=10.0,
                        clock=lambda: now[0])

    def run(seconds, throttle=0.0, steering=0.0):
        for _ in range(round(seconds / 0.025)):
            now[0] += 0.025
            actuator.tick(throttle, steering)
    return actuator, transport, run


def last(transport, command):
    return [f.payload[0] for f in transport.commands if f.identifier == command][-1]


def test_becomes_ready_alone_and_holds_neutral_until_then():
    actuator, transport, run = make_actuator()
    run(11.0, 20.0, 80.0)
    assert actuator.status == 'starting'
    assert {f.payload[0] for f in transport.commands
            if f.identifier in (Command.THROTTLE, Command.STEERING)} == {90}
    run(2.0, 0.0, 80.0)
    assert actuator.status == 'ready' and last(transport, Command.STEERING) == 162


def test_stop_is_neutral_and_final_and_lost_board_stops():
    actuator, transport, run = make_actuator()
    run(13.0, 0.0, 40.0)
    actuator.stop('emergency stop')
    assert last(transport, Command.STEERING) == 90 and last(transport, Command.EMERGENCY_STOP) == 1
    count = len(transport.commands)
    run(1.0, 0.0, 40.0)
    assert actuator.status == 'stopped' and len(transport.commands) == count
    actuator, transport, run = make_actuator()
    run(13.0)
    transport.respond = False
    run(2.6)
    assert actuator.status == 'stopped'


def make_node(**overrides):
    node = object.__new__(ActuationNode)
    node.__dict__.update(dict(
        actuator=SimpleNamespace(ready=True), commands={}, command_timeout=0.25,
        throttle_locked=True, throttle_limit=20.0, raw_left=-80.0, raw_right=80.0,
        wheelbase=0.36, steering_tables={'left': LEFT, 'right': RIGHT},
        speed_tables={'forward': ([0.0], [0.0]), 'reverse': ([0.0], [0.0])},
        warnings=[]), **overrides)
    node._warn = node.warnings.append
    return node


def percent(throttle, steering):
    return SimpleNamespace(x=throttle, y=steering, z=0.0)


def test_ackermann_uses_measured_tables_without_extrapolation():
    node = make_node()
    for angle, raw in ((0.1584, -20.0), (-0.1420, 20.0), (1.0, -40.0), (-1.0, 40.0), (0.0, 0.0)):
        node._on_ackermann(SimpleNamespace(speed=0.0, steering_angle=angle))
        assert math.isclose(node.commands['ackermann'][1], raw, abs_tol=1e-9)
    assert math.isclose(interpolate(0.1265, *LEFT), 15.0)
    assert node._estimated_angle(-20.0) == 0.1584 and node._estimated_angle(41.0) is None
    node.commands.clear()
    node._on_ackermann(SimpleNamespace(speed=math.nan, steering_angle=0.0))
    assert not node.commands


def test_cmd_vel_converts_yaw_rate_with_the_wheelbase():
    node = make_node()
    yaw = 0.5 * math.tan(0.1584) / 0.36
    node._on_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=0.5), angular=SimpleNamespace(z=yaw)))
    assert math.isclose(node.commands['cmd_vel'][1], -20.0)
    assert node.commands['cmd_vel'][0] == 0.0  # speed not calibrated


def test_measured_speed_tables_give_the_measured_bytes_and_are_never_exceeded():
    path = Path(__file__).parents[1] / 'config/actuation.yaml'
    config = yaml.safe_load(path.read_text())['vehicle_actuation']['ros__parameters']
    tables = {way: (config[f'{way}_speed_mps'], config[f'{way}_throttle_percent'])
              for way in ('forward', 'reverse')}
    node = make_node(throttle_locked=False, throttle_limit=15.0, speed_tables=tables)
    for speed, byte in ((0.0, 90), (0.19, 98), (0.33, 99), (0.40, 100), (0.75, 103), (3.0, 103),
                        (-0.22, 79), (-0.53, 76), (-3.0, 76)):
        node._on_ackermann(SimpleNamespace(speed=speed, steering_angle=0.0))
        assert percent_to_servo(node.commands['ackermann'][0]) == byte, speed


def test_throttle_lock_applies_to_every_source_but_keeps_steering():
    node = make_node()
    for source in ('keyboard', 'manual', 'dashboard'):
        node._on_percent(source, percent(10.0, 100.0))
        assert node.commands[source][:2] == (0.0, 80.0)
    unlocked = make_node(throttle_locked=False)
    unlocked._on_percent('keyboard', percent(10.0, -100.0))
    assert unlocked.commands['keyboard'][:2] == (10.0, -80.0)
    node.commands.clear()
    node._on_percent('manual', percent(21.0, 0.0))
    node._on_percent('manual', percent(0.0, 101.0))
    assert not node.commands


def test_priority_and_no_resume_of_an_overridden_source():
    held = set()
    commands = {'ackermann': (0.0, 2.0, 1.0)}
    assert select_command(commands, held, 0.9)[0] == 'ackermann'
    commands.update(ackermann=(0.0, 2.0, 9.0), keyboard=(0.0, 0.0, 5.0))
    assert select_command(commands, held, 4.9) == ('keyboard', 0.0, 0.0)
    assert select_command(commands, held, 5.0) == (None, 0.0, 0.0)  # keyboard lost: neutral
    commands['ackermann'] = (0.0, 0.0, 9.0)                         # sends neutral: released
    select_command(commands, held, 5.1)
    commands['ackermann'] = (0.0, 3.0, 9.0)
    assert select_command(commands, held, 5.2) == ('ackermann', 0.0, 3.0)
    assert select_command(commands, held, 9.0) == (None, 0.0, 0.0)  # expired


def test_throttle_does_not_resume_after_a_dropout_until_neutral():
    held, commands = set(), {'keyboard': (10.0, 0.0, 1.0)}
    assert select_command(commands, held, 0.9) == ('keyboard', 10.0, 0.0)
    assert select_command(commands, held, 1.0) == (None, 0.0, 0.0)  # timed out
    commands['keyboard'] = (10.0, 0.0, 2.0)                         # W still held
    assert select_command(commands, held, 1.1) == (None, 0.0, 0.0)
    commands['keyboard'] = (0.0, 0.0, 2.0)                          # released
    assert select_command(commands, held, 1.2) == ('keyboard', 0.0, 0.0)
    commands['keyboard'] = (1.0, 0.0, 2.0)                          # pressed again: ramps from 1 %
    assert select_command(commands, held, 1.3) == ('keyboard', 1.0, 0.0)


def test_keyboard_ramp_release_and_combined_axes():
    controls = KeyControls(steering_limit=100.0)
    for i in range(40):  # autorepeat cannot exceed the 10 %/s ramp
        controls.key('w', 0.025 * i)
    assert controls.throttle == 10.0
    controls.key('s', 1.01)  # opposite key: straight to neutral
    assert controls.throttle == 0.0
    controls = KeyControls(steering_limit=100.0, throttle_ramp=1000.0, steering_ramp=1000.0)
    for i in range(30):
        controls.hold('aw', 0.02 * i)
    assert (controls.throttle, controls.steering) == (20.0, -30.0)
    controls.hold('w', 0.60)
    assert (controls.throttle, controls.steering) == (20.0, 0.0)
    assert controls.expire(0.60 + 0.18) and controls.throttle == 0.0
    assert percent_to_servo(20.0) == 108 and percent_to_servo(-20.0) == 72


def test_stale_key_burst_is_discarded_but_stop_still_works():
    calls = []
    node = SimpleNamespace(controls=KeyControls(), MAX_MOTION_BURST=TeleopNode.MAX_MOTION_BURST,
                           get_logger=lambda: SimpleNamespace(warning=lambda _m: None))
    node.key = lambda k, now: TeleopNode.key(node, k, now)
    node.neutral = node.controls.neutral
    node.emergency_stop = lambda: calls.append('stop')
    assert TeleopNode.handle_input(node, 'w', 0.0) and node.controls.throttle == 1.0
    assert TeleopNode.handle_input(node, 'w' * 21, 0.15) and node.controls.throttle == 0.0
    assert TeleopNode.handle_input(node, 'w' * 25 + 'q', 0.2) and calls == ['stop']
    assert not TeleopNode.handle_input(node, '', 0.3)
