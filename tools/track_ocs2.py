#!/usr/bin/env python3
"""track_ocs2.py — summarise an OCS2 run's base trajectory from /odom.

This used to live only in /tmp and was lost to a reboot, which made every sweep report
NO_ODOM even though the controller stack was running perfectly. It lives in the
workspace now, and sweep_stairs.sh copies it to /tmp itself.

    python3 track_ocs2.py <seconds>

The output lines below are PARSED by sweep_stairs.sh — keep these exact shapes:
    MAX z = <f>
    y range [<+f> .. <+f>]
    dx=<+f> dy=<+f>
    END x=<+f> y=<+f> z=<f>        (must start the line)
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0

# Subscribe BEST_EFFORT so this works against EITHER publisher: /odom is RELIABLE in
# sim (ros2_control) and RELIABLE on hardware (odom_to_map.py bridges the cage's
# BEST_EFFORT mocap chain). A BEST_EFFORT subscriber accepts a RELIABLE publisher; the
# reverse is an incompatible-QoS silent no-data, which is the trap this project has
# already hit twice.
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST, depth=10)


class Track(Node):
    def __init__(self):
        super().__init__("track_ocs2")
        self.rows = []
        self.create_subscription(Odometry, "/odom", self.cb, QOS)

    def cb(self, m):
        p = m.pose.pose.position
        self.rows.append((time.time(), p.x, p.y, p.z))


def main():
    rclpy.init()
    n = Track()
    t_end = time.time() + DUR
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    r = n.rows
    if not r:
        print("NO_ODOM - nothing published on /odom")
        return
    xs = [a[1] for a in r]
    ys = [a[2] for a in r]
    zs = [a[3] for a in r]
    print(f"samples {len(r)} over {r[-1][0] - r[0][0]:.1f} s")
    print(f"MAX z = {max(zs):.3f}")
    print(f"x range [{min(xs):+.3f} .. {max(xs):+.3f}]")
    print(f"y range [{min(ys):+.3f} .. {max(ys):+.3f}]")
    print(f"dx={xs[-1] - xs[0]:+.3f} dy={ys[-1] - ys[0]:+.3f}")
    print(f"END x={xs[-1]:+.3f} y={ys[-1]:+.3f} z={zs[-1]:.3f}")


if __name__ == "__main__":
    main()
