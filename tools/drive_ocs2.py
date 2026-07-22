#!/usr/bin/env python3
"""drive_ocs2.py — drive the OCS2 perceptive controller: stand (command=2) then trot (command=3),
with an optional LATERAL HOLD that keeps the robot on its start centre-line (fights the sideways
slide on the stairs). Heading hold is already on inside the controller (TargetManager).

/control_input (control_input_msgs/Inputs): command 2 = OCS2 stance, 3 = OCS2 trot; ly = forward,
lx = lateral, rx = yaw.  Lateral hold reads /odom (nav_msgs/Odometry) base y and commands lx.

  --stand=<s>    seconds of stance before trotting (default 6)
  --speed=<0..1> forward ly during trot (default 0.4)
  --dur=<s>      total seconds (default 60)
  --lathold=<k>  lateral P-gain to hold y=y0 (default 1.2; 0 disables)
  --latmax=<0..1> max lateral command (default 0.35)
  --yaw=<0..1>   extra yaw rx (default 0)
"""
import sys, time
import rclpy
from rclpy.node import Node
from control_input_msgs.msg import Inputs
from nav_msgs.msg import Odometry


def argf(f, d):
    return float(next((a.split("=")[1] for a in sys.argv if a.startswith(f + "=")), d))


class Drive(Node):
    def __init__(self):
        super().__init__("drive_ocs2")
        self.stand = argf("--stand", 6.0)
        self.speed = argf("--speed", 0.4)
        self.dur = argf("--dur", 60.0)
        self.lathold = argf("--lathold", 1.2)
        self.latmax = argf("--latmax", 0.35)
        self.yaw = argf("--yaw", 0.0)
        self.pub = self.create_publisher(Inputs, "/control_input", 10)
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.y = None
        self.y0 = None            # centre-line captured at trot onset
        self.t0 = time.time()
        self.phase = ""
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz
        self.get_logger().info(
            f"drive_ocs2: stand {self.stand}s -> trot ly={self.speed}, lateral-hold k={self.lathold}")

    def _odom(self, m):
        self.y = m.pose.pose.position.y

    def tick(self):
        t = time.time() - self.t0
        m = Inputs()
        if t < self.stand:
            m.command = 2; m.ly = 0.0; m.lx = 0.0; m.rx = 0.0; m.ry = 0.0
            ph = "STAND"
        else:
            if self.y0 is None and self.y is not None:
                self.y0 = self.y                       # lock centre-line at trot onset
            r = min(1.0, (t - self.stand) / 1.5)       # ramp forward speed
            lx = 0.0
            if self.lathold > 0 and self.y is not None and self.y0 is not None:
                err = self.y - self.y0                 # +err = drifted +y
                lx = max(-self.latmax, min(self.latmax, self.lathold * err))
            m.command = 3
            m.ly = float(self.speed * r)
            m.lx = float(lx)
            m.rx = float(self.yaw * r)
            m.ry = 0.0
            ph = "TROT"
        if ph != self.phase:
            self.phase = ph
            self.get_logger().info(f"[t={t:.1f}] -> {ph}")
        self.pub.publish(m)
        if self.dur > 0 and t > self.dur:
            self.get_logger().info("done"); rclpy.shutdown()


def main():
    rclpy.init()
    try:
        rclpy.spin(Drive())
    except Exception:
        pass


if __name__ == "__main__":
    main()
