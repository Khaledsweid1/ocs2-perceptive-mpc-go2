#!/usr/bin/env python3
"""eth_obs_to_odom.py — republish ETH's MPC observation as nav_msgs/Odometry on /odom.

terrain_elevation_pub.py centres its ray-cast elevation map on the robot's /odom pose, but
ETH's dummy MRT publishes state on anymal_mpc_observation instead. This bridges the two so
the perceptive pipeline (elevation map -> convex decomposition -> planar_terrain) tracks the
robot without touching either side.

State layout is [euler XYZ(3), position(3), omega(3), v(3), joints(12)] -- the same layout
drive_eth_go2.py publishes targets in.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ocs2_msgs.msg import MpcObservation


def euler_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


class Bridge(Node):
    def __init__(self):
        super().__init__("eth_obs_to_odom")
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(MpcObservation, "anymal_mpc_observation", self._cb, 1)
        self.n = 0

    def _cb(self, m):
        s = list(m.state.value)
        if len(s) < 12:
            return
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = "odom"
        o.child_frame_id = "base"
        o.pose.pose.position.x = float(s[3])
        o.pose.pose.position.y = float(s[4])
        o.pose.pose.position.z = float(s[5])
        w, x, y, z = euler_to_quat(s[0], s[1], s[2])
        o.pose.pose.orientation.w = w
        o.pose.pose.orientation.x = x
        o.pose.pose.orientation.y = y
        o.pose.pose.orientation.z = z
        o.twist.twist.linear.x = float(s[9])
        o.twist.twist.linear.y = float(s[10])
        o.twist.twist.linear.z = float(s[11])
        self.pub.publish(o)
        self.n += 1
        if self.n % 400 == 1:
            self.get_logger().info("odom from MPC obs: x=%.2f y=%.2f z=%.3f" %
                                   (s[3], s[4], s[5]))


def main():
    rclpy.init()
    n = Bridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
