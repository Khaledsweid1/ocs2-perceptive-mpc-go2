#!/usr/bin/env python3
"""odom_to_map.py — rotate /odom from the OptiTrack TRACKER frame into the MAP frame.

WHY THIS EXISTS (2026-11-17):
  The cage staircase XML is authored in the MAP frame (stairs along +x). The cage's
  mocap chain publishes /odom by differentiating /robot_pose with NO rotation, so
  /odom is in the TRACKER frame -- the staircase physically runs along tracker -y,
  which run_stairs.sh corrects with map_yaw=1.5708 applied INSIDE the map-lookup
  node. terrain_elevation_pub.py has no such correction: it samples the scene XML
  at the raw /odom xy. Feeding it tracker-frame odom samples the map 90 deg off,
  which on a staircase means footholds planned against the wrong geometry.

  This node applies the same rotation the cage map-lookup applies, so the OCS2
  perceptive pipeline sees pose and terrain in ONE consistent frame.

      p_map = Rz(map_yaw) @ p_tracker        (also rotates the twist and the yaw)

Params:  in_topic (/odom), out_topic (/odom_map), map_yaw [rad] (1.5708),
         frame_id (map)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)


class OdomToMap(Node):
    def __init__(self):
        super().__init__("odom_to_map")
        p = self.declare_parameter
        p("in_topic", "/odom")
        p("out_topic", "/odom_map")
        p("map_yaw", 1.5708)
        p("frame_id", "map")
        # reliable:=true publishes RELIABLE instead of BEST_EFFORT. The OCS2
        # FromOdomTopic estimator and terrain_elevation_pub both subscribe RELIABLE,
        # while the cage mocap chain publishes BEST_EFFORT -- incompatible, and rclpy
        # only warns ("No messages will be sent to it"). This node is the bridge, so
        # it also bridges the QoS.
        p("reliable", True)
        g = lambda n: self.get_parameter(n).value
        self.yaw = float(g("map_yaw"))
        self.c, self.s = math.cos(self.yaw), math.sin(self.yaw)
        self.frame = g("frame_id")
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=10) \
            if bool(g("reliable")) else SENSOR_QOS
        self.pub = self.create_publisher(Odometry, g("out_topic"), pub_qos)
        self.create_subscription(Odometry, g("in_topic"), self.cb, SENSOR_QOS)
        self.get_logger().info(
            f"odom_to_map: {g('in_topic')} -> {g('out_topic')}, "
            f"map_yaw={self.yaw:.4f} rad ({math.degrees(self.yaw):.1f} deg)")

    def _rot(self, x, y):
        return self.c * x - self.s * y, self.s * x + self.c * y

    def cb(self, m):
        o = Odometry()
        o.header = m.header
        o.header.frame_id = self.frame
        o.child_frame_id = m.child_frame_id
        pos = m.pose.pose.position
        x, y = self._rot(pos.x, pos.y)
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.position.z = pos.z
        # Rotate the orientation about z by map_yaw: q_map = q_yaw * q_tracker.
        q = m.pose.pose.orientation
        cz, sz = math.cos(self.yaw / 2.0), math.sin(self.yaw / 2.0)
        o.pose.pose.orientation.w = cz * q.w - sz * q.z
        o.pose.pose.orientation.x = cz * q.x - sz * q.y
        o.pose.pose.orientation.y = cz * q.y + sz * q.x
        o.pose.pose.orientation.z = cz * q.z + sz * q.w
        # mocap_odom_node reports the twist in the BODY frame (REP-105), which is
        # unaffected by a world-frame rotation -- pass it through unchanged.
        o.twist = m.twist
        self.pub.publish(o)


def main():
    rclpy.init()
    n = OdomToMap()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
