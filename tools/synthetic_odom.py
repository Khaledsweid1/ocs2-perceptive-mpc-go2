#!/usr/bin/env python3
"""synthetic_odom.py — fake /odom so the perception pipeline can run WITHOUT the OCS2 controller.

The elevation source (terrain_elevation_pub.py) centers its map on /odom, and the convex plane
decomposition segments that map. Neither needs the MPC/hardware — only /odom. This publishes a
nav_msgs/Odometry on /odom that slowly sweeps the robot forward through the rough course, so we
can watch the heightmap + convex segmentation update in RViz and isolate whether PERCEPTION works
(independently of the DDS-hardware/MPC link).

  --x0=<m>     start x (default 0.5)
  --x1=<m>     end x   (default 9.0)
  --speed=<m/s> sweep speed (default 0.15)
  --y=<m>      lateral offset (default 0.0)
  --z=<m>      base height (default 0.35, unused by the map)
  --hold=<s>   seconds to hold at x0 before sweeping (default 3)
  --loop       ping-pong forever (default: stop at x1 and hold)
"""
import sys, time, math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def argf(f, d):
    return float(next((a.split("=")[1] for a in sys.argv if a.startswith(f + "=")), d))


class SynthOdom(Node):
    def __init__(self):
        super().__init__("synthetic_odom")
        self.x0 = argf("--x0", 0.5)
        self.x1 = argf("--x1", 9.0)
        self.speed = argf("--speed", 0.15)
        self.y = argf("--y", 0.0)
        self.z = argf("--z", 0.35)
        self.hold = argf("--hold", 3.0)
        self.loop = "--loop" in sys.argv
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.t0 = time.time()
        self.span = max(1e-3, abs(self.x1 - self.x0))
        self.timer = self.create_timer(0.02, self.tick)  # 50 Hz
        self.get_logger().info(
            f"synthetic_odom: x {self.x0}->{self.x1} @ {self.speed} m/s, y={self.y}, "
            f"hold={self.hold}s, loop={self.loop}")

    def _x_at(self, t):
        if t < self.hold:
            return self.x0
        d = self.speed * (t - self.hold)
        if self.loop:
            phase = (d / self.span) % 2.0
            frac = phase if phase <= 1.0 else (2.0 - phase)
            return self.x0 + (self.x1 - self.x0) * frac
        frac = min(1.0, d / self.span)
        return self.x0 + (self.x1 - self.x0) * frac

    def tick(self):
        t = time.time() - self.t0
        m = Odometry()
        m.header.frame_id = "odom"
        m.header.stamp = self.get_clock().now().to_msg()
        m.child_frame_id = "base_link"
        m.pose.pose.position.x = float(self._x_at(t))
        m.pose.pose.position.y = float(self.y)
        m.pose.pose.position.z = float(self.z)
        m.pose.pose.orientation.w = 1.0
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(SynthOdom())
    except Exception:
        pass


if __name__ == "__main__":
    main()
