# Safety and operation

## Rules

1. **Propulsion switch.** Keep a hand near it whenever propulsion is on. It is the only way to stop the
   motor if the ESC neutral trim is wrong: in that fault the motor runs while neutral is being sent.
2. **After handling the car** (transport, battery change, touching the ESC): wheels raised, propulsion on,
   controller ready, no command → the wheels must stay still. If they turn, switch off and re-trim.
3. **No arming step.** Once `/vehicle_actuation/state` is `ready`, any command acts immediately.
4. **Throttle limit 15 %** (≈0.75 m/s forward, 0.53 m/s reverse). 20 % stays locked until it has been
   measured with at least 6 m of clear floor.
5. **First test of any new command source:** wheels raised.
6. Do not weaken timeouts: 180 ms keyboard, 200 ms dashboard, 250 ms actuator, 150 ms link latency.

## Start

```bash
ros2 launch audi_car_ros vehicle.launch.py serial_port:=/dev/serial/by-path/<role-4> sensors:=true
ros2 topic echo /vehicle_actuation/state      # "starting" ≈13 s (10 s neutral), then "ready"
```

Start only one actuator node per board: a second process cannot open the port (exclusive lock) and stops.
Then one command source: `teleop_node` in its own terminal (highest priority), the dashboard
(`ros2 run audi_car_ros dashboard`, reached through an SSH tunnel) with the browser or Android app, or
`/ackermann_cmd`, `/cmd_vel`, RQT.

## Stop

| Action | Effect |
|---|---|
| release keys / stop publishing | neutral within 180–250 ms |
| `ros2 topic pub --once /vehicle_actuation/emergency_stop std_msgs/msg/Bool "{data: true}"`, `ros2 service call /vehicle_actuation/stop std_srvs/srv/Trigger`, Q in teleop, dashboard/app E-STOP | neutral + firmware e-stop, **latched** until the actuator node restarts |
| Ctrl-C on the launch | node shutdown sends neutral + e-stop |
| propulsion switch | the only physical cut of the drive motor |

After an e-stop: find the cause, then restart the launch.

## Dropouts

If a source stops sending while throttle is applied, the actuator holds neutral **until that source sends
both axes at zero**. A ROS program must therefore publish zero first, then its speed (`speed_command.py`
does this). After a link stall > 0.6 s, a motion publisher must pause 0.5 s before it can drive again.

## Data logging

`raw_tx_logging` stays `false` except during dedicated tests: it fills the Jetson disk quickly.
