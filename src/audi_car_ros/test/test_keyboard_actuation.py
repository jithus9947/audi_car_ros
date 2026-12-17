from types import SimpleNamespace

from audi_car_ros.actuation_node import ActuationNode
from audi_car_ros.protocol import percent_to_servo
from audi_car_ros.teleop_node import InputLease, TeleopNode


def test_one_percent_steps_are_time_ramped_and_release_is_immediate():
    controls = InputLease()  # throttle 1% steps at 10 %/s, steering 1% at 40 %/s
    controls.arm(0.0)
    # 40 autorepeat keys in 1 s cannot exceed the 10 %/s ramp.
    for i in range(40):
        controls.key('w', 0.025 * i)
        controls.expire(0.025 * i)
    assert controls.throttle == 10.0
    controls.key('w', 1.0)
    for _ in range(30):
        controls.key('w', 1.0)  # same-instant burst: at most one step
    assert controls.throttle == 11.0
    assert percent_to_servo(1.0) == 90 and percent_to_servo(2.0) == 91
    assert percent_to_servo(-1.0) == 89 and percent_to_servo(20.0) == 108
    # Opposite key is immediate neutral, then ramps into reverse.
    controls.key('s', 1.01)
    assert controls.throttle == 0.0
    controls.key('s', 1.12)
    assert controls.throttle == -1.0
    # Release: lease expiry is immediate, not ramped.
    assert controls.expire(1.12 + 0.18)
    assert controls.throttle == 0.0


def test_limits_configurable_to_80_and_clamped():
    controls = InputLease(throttle_limit=80.0, steering_limit=80.0, throttle_ramp=1000.0)
    controls.arm(0.0)
    for i in range(200):
        controls.key('w', 0.01 * i)
    assert controls.throttle == 80.0
    for bad in (dict(throttle_limit=81.0), dict(steering_limit=101.0), dict(throttle_ramp=0.0)):
        try:
            InputLease(**bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_axes_have_independent_deadman_leases():
    controls = InputLease()
    controls.arm(0.0)
    controls.key('w', 0.0)
    # Holding D (autorepeat) must not keep a released W alive.
    for t in (0.05, 0.10, 0.15, 0.20):
        controls.key('d', t)
        controls.expire(t)
    assert controls.throttle == 0.0
    assert controls.steering == 4.0
    # Repeats faster than the lease keep throttle and ramp to the limit.
    for i in range(10):
        controls.key('w', 0.21 + 0.03 * i)
        controls.expire(0.21 + 0.03 * i)
    assert controls.throttle == 3.0
    assert controls.expire(0.21 + 0.03 * 9 + 0.18)
    assert controls.throttle == 0.0 and controls.steering == 0.0


def test_space_immediately_clears_both_keyboard_axes():
    controls = InputLease()
    controls.arm(0.0)
    controls.key('w', 0.01)
    controls.key('d', 0.02)
    published = []
    node = SimpleNamespace(
        controls=controls,
        publish=lambda: published.append((controls.throttle, controls.steering)),
    )

    assert TeleopNode.key(node, ' ', 0.03)
    assert published == [(0.0, 0.0)]


def test_command_ownership_is_strictly_exclusive():
    node = object.__new__(ActuationNode)
    node._steady_clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)
    )
    node._active_source = 'dashboard_command_percent'
    node._source_deadline = 1.25
    node.settings = SimpleNamespace(command_timeout=0.25)
    node.controller = SimpleNamespace(accept_command=lambda *_args, **_kwargs: True)
    node._last_rejection_log = {}
    node.get_logger = lambda: SimpleNamespace(error=lambda _message: None)

    # An active dashboard/Android lease cannot be pre-empted by the keyboard (or RQT)...
    assert not node._accept('teleop_command_percent', 5.0, 0.0)
    assert not node._accept('manual_percent', 5.0, 0.0)
    assert node._active_source == 'dashboard_command_percent'
    # ...and the keyboard keeps ownership against the dashboard likewise.
    node._active_source = 'teleop_command_percent'
    assert not node._source_permitted('dashboard_command_percent')


def test_stale_key_burst_is_discarded_but_stop_keys_still_work():
    controls = InputLease()
    controls.arm(0.0)
    calls = []
    node = SimpleNamespace(
        controls=controls, MAX_MOTION_BURST=TeleopNode.MAX_MOTION_BURST,
        publish=lambda: calls.append('pub'),
        get_logger=lambda: SimpleNamespace(warning=lambda _m: None),
    )
    node.key = lambda k, now: TeleopNode.key(node, k, now)
    node.stop = lambda: calls.append('stop')
    assert TeleopNode.handle_input(node, 'w', 0.0)
    assert controls.throttle == 1.0
    # Normal Wi-Fi batching (~10 repeats) only refreshes the lease: one ramp step at most.
    assert TeleopNode.handle_input(node, 'w' * 10, 0.15)
    assert controls.throttle == 2.0
    # A >0.5 s stall backlog is discarded to neutral, never replayed.
    assert TeleopNode.handle_input(node, 'w' * 21, 0.3)
    assert controls.throttle == 0.0
    # Stop keys inside a burst are still honoured; EOF (closed pty) stops and exits.
    assert TeleopNode.handle_input(node, 'w' * 25 + 'q', 0.31)
    assert 'stop' in calls
    assert not TeleopNode.handle_input(node, '', 0.07)


def _disarmed_controller():
    from audi_car_ros.controller import Controller, Settings, State
    from audi_car_ros.serial_transport import MockTransport
    now = [0.0]
    transport = MockTransport()
    controller = Controller(transport, Settings(boot_wait=0.0, startup_neutral=0.0),
                            clock=lambda: now[0])
    for _ in range(5):
        now[0] += 0.02
        controller.tick()
    assert controller.state == State.DISARMED
    return controller, transport, now


def _sent_lights(transport):
    from audi_car_ros.protocol import Command
    return [frame.payload[0] for frame in transport.commands if frame.identifier == Command.LIGHT]


def test_lights_work_disarmed_without_arming_and_never_after_fault():
    from audi_car_ros.controller import State
    controller, transport, now = _disarmed_controller()
    for mask in (0x01, 0x04, 0x20, 0x08, 0x10, 0x18, 0x3D, 0x00):  # all seven functions
        ok, reason = controller.set_lights(mask)
        assert ok, reason
        now[0] += 0.02
        controller.tick()
        assert _sent_lights(transport)[-1] == mask
        assert controller.state == State.DISARMED  # lights never arm propulsion
    ok, reason = controller.set_lights(0x02)       # undefined bit: rejected, no fault
    assert not ok and 'undefined' in reason and controller.state == State.DISARMED
    controller.set_lights(0x18)
    ok, _ = controller.arm(False)                  # disarm keeps non-motion lights
    assert ok and controller.lights == 0x18
    controller.fault('operator emergency stop (latched until restart)')
    assert controller.lights == 0 and _sent_lights(transport)[-1] == 0
    ok, reason = controller.set_lights(0x01)       # e-stop latch is not bypassed
    assert not ok and 'FAULT' in reason and controller.state == State.FAULT


def test_key_state_holds_both_axes_and_release_is_per_axis():
    controls = InputLease(throttle_ramp=1000.0, steering_ramp=1000.0)
    controls.arm(0.0)
    for i in range(30):
        controls.hold('aw', 0.02 * i)          # W+A together
    assert controls.throttle == 20.0 and controls.steering == -20.0
    controls.hold('w', 0.62)                   # release A only
    assert controls.steering == 0.0 and controls.throttle == 20.0
    controls.hold('ds', 0.64)                  # S+D: throttle straight to neutral, then reverse
    assert controls.throttle == 0.0 and controls.steering == 1.0
    controls.hold('dsw', 0.66)                 # opposite throttle keys: neutral; D kept
    assert controls.throttle == 0.0
    assert controls.steering == 2.0
    assert controls.expire(0.66 + 0.18)        # window stops sending: 180 ms deadman
    assert controls.steering == 0.0


def test_normalized_steering_maps_to_verified_raw_endpoints():
    from audi_car_ros.controller import Controller, Settings
    from audi_car_ros.serial_transport import MockTransport
    c = Controller(MockTransport(), Settings(steering_raw_left=-40.0, steering_raw_right=40.0))
    assert c.steering_raw(100.0) == 40.0 and c.steering_raw(-100.0) == -40.0
    assert percent_to_servo(c.steering_raw(100.0)) == 126 and percent_to_servo(c.steering_raw(-100.0)) == 54
    assert c.steering_normalized(20.0) == 50.0 and c.steering_normalized(-40.0) == -100.0
    assert c.steering_normalized(41.0) is None  # never beyond a verified endpoint
