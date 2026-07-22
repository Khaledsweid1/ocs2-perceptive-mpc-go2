#!/usr/bin/env python3
"""drive_walk.py — command the OCS2 perceptive controller to stand then walk forward.

Publishes /control_input (control_input_msgs/Inputs) at 50 Hz:
  command = 2  -> OCS2/MPC state (StateOCS2.checkChange: any command != 1 stays OCS2)
  ly          -> forward joystick fraction (cmdGoal[0] = ly * targetDisplacementVelocity)
  lx          -> lateral, rx -> yaw rate
ly is held at 0 for --stand seconds so the stand-up ramp + settle window finish, then
ramped to --speed over 1 s.

  --speed=<0..1>  forward fraction (default 0.5)
  --stand=<sec>   zero-velocity hold before walking (default 9)
  --dur=<sec>     total seconds, 0 = forever (default 30)
  --lat=<0..1>    lateral lx (default 0)
  --yaw=<0..1>    yaw rx (default 0)
"""
import sys, time
import rclpy
from rclpy.node import Node
from control_input_msgs.msg import Inputs


def argf(f, d):
    return float(next((a.split("=")[1] for a in sys.argv if a.startswith(f + "=")), d))


class Drive(Node):
    def __init__(self):
        super().__init__("drive_walk")
        self.speed = argf("--speed", 0.5)
        self.stand = argf("--stand", 9.0)
        self.dur = argf("--dur", 30.0)
        self.lat = argf("--lat", 0.0)
        self.yaw = argf("--yaw", 0.0)
        self.pub = self.create_publisher(Inputs, "/control_input", 10)
        self.t0 = time.time()
        self.timer = self.create_timer(0.02, self.tick)
        self.get_logger().info(
            f"drive_walk: speed={self.speed} stand={self.stand}s dur={self.dur}s "
            f"lat={self.lat} yaw={self.yaw}")

    def tick(self):
        t = time.time() - self.t0
        m = Inputs()
        m.command = 2
        if t < self.stand:
            m.ly = 0.0; m.lx = 0.0; m.rx = 0.0; m.ry = 0.0
        else:
            r = min(1.0, (t - self.stand) / 1.0)   # 1 s ramp-in
            m.ly = float(self.speed * r)
            m.lx = float(self.lat * r)
            m.rx = float(self.yaw * r)
            m.ry = 0.0
        self.pub.publish(m)
        if self.dur > 0 and t > self.dur:
            self.get_logger().info("drive_walk done")
            rclpy.shutdown()


def main():
    rclpy.init()
    try:
        rclpy.spin(Drive())
    except Exception:
        pass


if __name__ == "__main__":
    main()
