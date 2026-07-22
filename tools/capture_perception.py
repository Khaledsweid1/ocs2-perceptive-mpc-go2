#!/usr/bin/env python3
"""capture_perception.py — snapshot the live perception pipeline into an npz for plotting.

Collects ONE fresh message from each of:
  /elevation_mapping/elevation_map_raw  (grid_map: 'elevation' layer)   -> heightmap
  /filtered_map                         (grid_map: 'segmentation' layer) -> convex-region labels
  /boundaries                           (MarkerArray, LINE_STRIP)        -> region outlines (odom frame)
  /odom                                 (Odometry)                       -> robot xy
and saves them to /tmp/perception_capture.npz. Uses only rclpy + numpy (no matplotlib), so it
runs in the ROS python. Plot separately with plot_perception.py.
"""
import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
from visualization_msgs.msg import MarkerArray
from nav_msgs.msg import Odometry


def decode_gridmap(msg, layer):
    """Return (Z[i,j], cx, cy, res, n) with Z[i,j] at world (cx+half-(i+.5)res, cy+half-(j+.5)res)."""
    if layer not in msg.layers:
        return None
    idx = list(msg.layers).index(layer)
    res = msg.info.resolution
    n = int(round(msg.info.length_x / res))
    cx = msg.info.pose.position.x
    cy = msg.info.pose.position.y
    flat = np.array(msg.data[idx].data, dtype=np.float32)
    # column-major: flat[j*n + i] = Z[i,j]  (matches terrain_elevation_pub layout)
    Z = flat.reshape(n, n).T
    return Z, cx, cy, res, n


class Capture(Node):
    def __init__(self):
        super().__init__("capture_perception")
        self.elev = None
        self.seg = None
        self.bounds = []
        self.robot = None
        self.create_subscription(GridMap, "/elevation_mapping/elevation_map_raw", self._elev, 1)
        self.create_subscription(GridMap, "/filtered_map", self._seg, 1)
        self.create_subscription(MarkerArray, "/boundaries", self._bounds, 1)
        self.create_subscription(Odometry, "/odom", self._odom, 10)

    def _elev(self, m):
        d = decode_gridmap(m, "elevation")
        if d is not None:
            self.elev = d

    def _seg(self, m):
        # the convex node's segmentation layer name varies; try common ones
        for lyr in ("segmentation", "plane_classification", "labels"):
            d = decode_gridmap(m, lyr)
            if d is not None:
                self.seg = (lyr, d)
                return
        # fall back: whatever the last (non-elevation) layer is
        lyrs = [l for l in m.layers if l not in ("elevation", "elevation_raw")]
        if lyrs:
            d = decode_gridmap(m, lyrs[-1])
            if d is not None:
                self.seg = (lyrs[-1], d)

    def _bounds(self, m):
        polys = []
        for mk in m.markers:
            if len(mk.points) >= 2:  # LINE_STRIP outline
                polys.append(np.array([[p.x, p.y] for p in mk.points], dtype=np.float32))
        if polys:
            self.bounds = polys

    def _odom(self, m):
        self.robot = (m.pose.pose.position.x, m.pose.pose.position.y)

    def have_all(self):
        return self.elev is not None and self.robot is not None and len(self.bounds) > 0


def main():
    rclpy.init()
    node = Capture()
    deadline = time.time() + 40.0
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.have_all() and node.seg is not None:
            time.sleep(0.3)  # let one more fresh frame settle
            rclpy.spin_once(node, timeout_sec=0.2)
            break
    if node.elev is None:
        print("FAIL: no elevation map received"); return
    Z, cx, cy, res, n = node.elev
    out = dict(elev_Z=Z, cx=np.float32(cx), cy=np.float32(cy), res=np.float32(res),
               n=np.int32(n), n_regions=np.int32(len(node.bounds)),
               robot=np.array(node.robot, np.float32))
    if node.seg is not None:
        out["seg_name"] = node.seg[0]
        out["seg_Z"] = node.seg[1][0]
    for k, poly in enumerate(node.bounds):
        out[f"bx_{k}"] = poly[:, 0]
        out[f"by_{k}"] = poly[:, 1]
    out["n_bounds"] = np.int32(len(node.bounds))
    np.savez("/tmp/perception_capture.npz", **out)
    print(f"OK: elevation {n}x{n} @ {res} m, center=({cx:.2f},{cy:.2f}), "
          f"robot=({node.robot[0]:.2f},{node.robot[1]:.2f}), "
          f"boundary polylines={len(node.bounds)}, "
          f"seg_layer={node.seg[0] if node.seg else None}, "
          f"z range [{float(Z.min()):.3f},{float(Z.max()):.3f}] m")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
