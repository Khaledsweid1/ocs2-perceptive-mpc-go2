#!/usr/bin/env python3
"""sim_state_ros.py — ROS side of the sim-state bridge. Receives the sim's ground-truth state over
UDP (from sim_state_udp.py) and publishes it so RViz + the elevation map mirror the MuJoCo robot:

  /odom          (nav_msgs/Odometry)      base pose in odom(=world) frame
  /joint_states  (sensor_msgs/JointState) real joint angles -> robot_state_publisher poses the mesh
  TF odom->base  so the RobotModel + terrain share the odom frame

Joint index -> name uses the unitree go2 motor order [FR, FL, RR, RL] x (hip, thigh, calf).
"""
import socket, json, threading
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

MOTOR = ["FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf",
         "RR_hip", "RR_thigh", "RR_calf", "RL_hip", "RL_thigh", "RL_calf"]
JOINTS = [f"{n}_joint" for n in MOTOR]


class Bridge(Node):
    def __init__(self):
        super().__init__("sim_state_bridge")
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.tfb = TransformBroadcaster(self)
        self.state = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 9871))
        threading.Thread(target=self._recv, daemon=True).start()
        self.create_timer(0.02, self._pub)
        self.get_logger().info("sim_state_bridge: UDP 9871 -> /odom, /joint_states, TF odom->base")

    def _recv(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(8192)
                self.state = json.loads(data.decode())
            except Exception:
                pass

    def _pub(self):
        if self.state is None:
            return
        s = self.state
        pos, quat, q = s["pos"], s["quat"], s["q"]  # quat = w,x,y,z
        now = self.get_clock().now().to_msg()

        od = Odometry()
        od.header.stamp = now; od.header.frame_id = "odom"; od.child_frame_id = "base"
        od.pose.pose.position.x = pos[0]; od.pose.pose.position.y = pos[1]; od.pose.pose.position.z = pos[2]
        od.pose.pose.orientation.w = quat[0]; od.pose.pose.orientation.x = quat[1]
        od.pose.pose.orientation.y = quat[2]; od.pose.pose.orientation.z = quat[3]
        self.odom_pub.publish(od)

        js = JointState()
        js.header.stamp = now; js.name = JOINTS; js.position = [float(x) for x in q]
        self.js_pub.publish(js)

        t = TransformStamped()
        t.header.stamp = now; t.header.frame_id = "odom"; t.child_frame_id = "base"
        t.transform.translation.x = pos[0]; t.transform.translation.y = pos[1]; t.transform.translation.z = pos[2]
        t.transform.rotation.w = quat[0]; t.transform.rotation.x = quat[1]
        t.transform.rotation.y = quat[2]; t.transform.rotation.z = quat[3]
        self.tfb.sendTransform(t)


def main():
    rclpy.init()
    try:
        rclpy.spin(Bridge())
    except Exception:
        pass


if __name__ == "__main__":
    main()
