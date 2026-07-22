#!/usr/bin/env python3
"""viz_helper.py — recolor the convex-decomposition region markers GREEN for RViz.

  /boundaries -> /boundaries_green   and   /insets -> /insets_green

(The robot pose / TF / joint_states now come from the sim-state bridge sim_state_ros.py, which
mirrors the MuJoCo ground truth — so this node only handles the green segmentation overlay.)
"""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import ColorRGBA

GREEN = ColorRGBA(r=0.0, g=1.0, b=0.2, a=1.0)


class VizHelper(Node):
    def __init__(self):
        super().__init__("viz_helper")
        self.bg_pub = self.create_publisher(MarkerArray, "/boundaries_green", 10)
        self.ig_pub = self.create_publisher(MarkerArray, "/insets_green", 10)
        self.create_subscription(MarkerArray, "/boundaries", self._bounds, 10)
        self.create_subscription(MarkerArray, "/insets", self._insets, 10)
        self.get_logger().info("viz_helper: recoloring regions green (/boundaries_green, /insets_green)")

    def _recolor(self, msg):
        for mk in msg.markers:
            mk.color = GREEN
            mk.colors = [GREEN for _ in mk.points] if mk.points else []
            if mk.scale.x < 0.005:
                mk.scale.x = 0.02
        return msg

    def _bounds(self, m):
        self.bg_pub.publish(self._recolor(m))

    def _insets(self, m):
        self.ig_pub.publish(self._recolor(m))


def main():
    rclpy.init()
    try:
        rclpy.spin(VizHelper())
    except Exception:
        pass


if __name__ == "__main__":
    main()
