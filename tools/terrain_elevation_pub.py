#!/usr/bin/env python3
"""terrain_elevation_pub.py — synthetic elevation-map source for the OCS2 perceptive MPC.

The unitree_mujoco sim has no depth camera, so this node synthesizes the elevation map that
elevation_mapping_cupy would normally provide. It publishes a grid_map on
/elevation_mapping/elevation_map_raw (layer 'elevation'), in the 'odom' frame, centred on the
robot (from /odom). Because frame_id == the convex node's target_frame_id ('odom'), the convex
plane decomposition needs no TF lookup.

  --scene <xml>   sample terrain height from a MuJoCo scene (rough terrain). Requires the
                  world<-odom offset, taken at startup from the sim ground-truth pose.
  (default)       flat terrain (elevation = 0), consistent with scene_flat.xml.

Run:  python3 terrain_elevation_pub.py [--scene /path/scene_rough.xml] [--size 5.0] [--res 0.04]
"""
import sys, math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from grid_map_msgs.msg import GridMap, GridMapInfo
from geometry_msgs.msg import Pose


def _argf(flag, d):
    return float(next((a.split("=")[1] for a in sys.argv if a.startswith(flag + "=")), d))


class ElevationPub(Node):
    def __init__(self):
        super().__init__("terrain_elevation_pub")
        self.size = _argf("--size", 5.0)        # map side length [m]
        self.res = _argf("--res", 0.04)         # cell size [m]
        self.n = int(round(self.size / self.res))
        self.scene = next((a.split("=")[1] for a in sys.argv if a.startswith("--scene=")), None)
        self.cx = 0.0; self.cy = 0.0            # robot odom xy (map centre)
        self.have_odom = False
        self._mj = None
        if self.scene:
            self._setup_mujoco(self.scene)
        # Publisher QoS (unchanged): the convex node expects a RELIABLE grid_map.
        qos = QoSProfile(depth=1); qos.reliability = ReliabilityPolicy.RELIABLE
        # --odom-topic / --odom-besteffort (added 2026-11-17 for the REAL robot).
        # Defaults reproduce the previous behaviour exactly (/odom, RELIABLE), so the
        # simulation path is unchanged. On hardware the cage mocap chain publishes
        # /odom BEST_EFFORT, which is INCOMPATIBLE with a RELIABLE subscription --
        # rclpy logs "No messages will be received from it" and the map silently never
        # centres on the robot. The pose also has to be rotated tracker->map first
        # (odom_to_map.py), hence the configurable topic.
        odom_topic = next((a.split("=", 1)[1] for a in sys.argv
                           if a.startswith("--odom-topic=")), "/odom")
        sub_qos = QoSProfile(depth=10)
        if "--odom-besteffort" in sys.argv:
            sub_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.sub = self.create_subscription(Odometry, odom_topic, self._odom_cb, sub_qos)
        self.pub = self.create_publisher(GridMap, "/elevation_mapping/elevation_map_raw", qos)
        self.timer = self.create_timer(0.2, self._tick)   # 5 Hz
        self.get_logger().info(
            f"elevation source: {'MuJoCo scene '+self.scene if self.scene else 'FLAT'} "
            f"| {self.size}x{self.size} m @ {self.res} m ({self.n}x{self.n}) frame=odom "
            f"| odom_topic={odom_topic} "
            f"{'BEST_EFFORT' if '--odom-besteffort' in sys.argv else 'RELIABLE'}")

    def _setup_mujoco(self, xml):
        import site  # launch subprocess strips user site-packages; add it back for `mujoco`
        for p in (site.getusersitepackages(),) if isinstance(site.getusersitepackages(), str) \
                else site.getusersitepackages():
            if p not in sys.path:
                sys.path.append(p)
        import mujoco
        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(xml)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.offset = None     # world<-odom xy offset, resolved from ground truth at first odom

    def _odom_cb(self, msg):
        self.cx = msg.pose.pose.position.x
        self.cy = msg.pose.pose.position.y
        self.have_odom = True

    def _sample_flat(self):
        return np.zeros((self.n, self.n), np.float32)

    def _sample_scene(self):
        # ray-cast straight down at each cell (world frame) to get terrain height
        mj = self._mj
        if self.offset is None:
            self.offset = (0.0, 0.0)   # assume odom≈world at start (robot spawns near origin)
        Z = np.zeros((self.n, self.n), np.float32)
        half = self.size / 2.0
        # grid_map index convention: cell (row=i, col=j) is at world (+x_max - i*res, +y_max - j*res),
        # i.e. index 0 is the +x / +y corner and index increases toward -x / -y. Sample in that
        # order so the published map is not flipped 180 deg (which reverses the terrain the robot
        # perceives and the base-pitch gradient).
        for i in range(self.n):
            wx = self.cx + self.offset[0] + half - (i + 0.5) * self.res
            for j in range(self.n):
                wy = self.cy + self.offset[1] + half - (j + 0.5) * self.res
                pnt = np.array([wx, wy, 5.0]); vec = np.array([0.0, 0.0, -1.0])
                geomid = np.zeros(1, np.int32)
                dist = mj.mj_ray(self.model, self.data, pnt, vec, None, 1, -1, geomid)
                gid = int(geomid[0])
                # Accept only static terrain (worldbody, body id 0). The ray otherwise hits the
                # robot's own body at the centre cells (where the controller reads the base-z
                # reference), which corrupts the terrain height and collapses the base.
                if dist >= 0 and gid >= 0 and self.model.geom_bodyid[gid] == 0:
                    Z[i, j] = 5.0 - dist
                else:
                    Z[i, j] = 0.0
        return Z

    def _tick(self):
        if not self.have_odom:
            return
        Z = self._sample_scene() if self.scene else self._sample_flat()
        msg = GridMap()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()
        info = GridMapInfo()
        info.resolution = self.res
        info.length_x = self.size
        info.length_y = self.size
        info.pose = Pose()
        info.pose.position.x = self.cx      # map centre in odom
        info.pose.position.y = self.cy
        info.pose.position.z = 0.0
        info.pose.orientation.w = 1.0
        msg.info = info
        msg.layers = ["elevation"]
        msg.basic_layers = ["elevation"]
        # grid_map data: column-major, outer dim = columns, inner dim = rows
        arr = Float32MultiArray()
        d0 = MultiArrayDimension(label="column_index", size=self.n, stride=self.n * self.n)
        d1 = MultiArrayDimension(label="row_index", size=self.n, stride=self.n)
        arr.layout.dim = [d0, d1]
        arr.data = Z.T.reshape(-1).astype(np.float32).tolist()   # column-major
        msg.data = [arr]
        msg.outer_start_index = 0
        msg.inner_start_index = 0
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ElevationPub())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
