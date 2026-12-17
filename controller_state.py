#!/usr/bin/env python3
"""Print the latched /vehicle_actuation/state once (Jazzy and Foxy; Foxy's echo lacks --once).

Exits 1 with no output if no controller state arrives within the timeout (default 3 s).
"""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def main():
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    rclpy.init()
    node = rclpy.create_node('controller_state_probe')
    got = []
    node.create_subscription(String, '/vehicle_actuation/state', lambda m: got.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + timeout
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if got:
        print(got[-1])
    return 0 if got else 1


if __name__ == '__main__':
    sys.exit(main())
