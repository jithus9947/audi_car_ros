# Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| Wheels turn although neutral is sent | ESC neutral trim (potentiometer) disturbed | propulsion switch off; re-trim with wheels raised. No software fix |
| State stays `starting` / goes `stopped` with "no board info" | wrong port, board not powered, DTR/RTS off, another process owns the port | `ros2 topic echo /vehicle_actuation/diagnostics`; re-identify the boards; check USB hub power |
| `stopped: wrong board role N` | ports swapped after rewiring | re-identify the boards and update the serial paths (generated configs relock the throttle) |
| Steering works, throttle does not | `throttle_locked: true` | intended until stop paths are checked; see `docs/hardware_setup.md` §3 |
| Throttle stays 0 after a pause or Ctrl-C | neutral hold after a dropout | send one zero command (release keys; ROS: speed 0 and steering 0) |
| Warning "… held after a dropout or override" | a lower source kept sending while overridden | stop it or send neutral |
| `speed limited to the measured 0.75 m/s` | command above the table | expected; tables end at 15 % |
| `cmd_vel ignored: this car cannot turn at zero speed` | yaw rate with `linear.x = 0` | send a speed with the turn |
| Commands from the laptop arrive late or the car stops briefly | Wi-Fi delay > 150 ms or link stall > 0.6 s | expected safety behaviour; pause the publisher 0.5 s, check the network |
| 0.33 s stalls when a ROS program starts | synchronous FastDDS publishing | `source setup_env.sh` (sets asynchronous mode) |
| Laptop `ros2 topic list` shows no vehicle topics | link not running | start `ros_link.py` (SSH link); topics are mirrored only by it |
| Dashboard API answers 423 `locked` | throttle locked | send throttle 0 or unlock (above) |
| Dashboard API answers 409 `busy` | keyboard/RQT has priority or another client drives | release the other source |
| `/scan` missing or `no_data` | LiDAR USB dropout | stop and restart `lidar.launch.py` |
| `install.sh: unsupported platform` | OS other than Ubuntu 24.04 / 20.04 | use a supported system; do not force |
| Jetson disk full | `raw_tx_logging: true` left on | set it to false; delete old ROS logs in `~/.ros/log` |
