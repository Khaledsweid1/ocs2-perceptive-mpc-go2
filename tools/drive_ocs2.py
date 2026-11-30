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
import time as time_mod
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
        # --laty: hold an ABSOLUTE y instead of "wherever we were at trot onset".
        #   The capture-at-onset behaviour bakes in any drift from the stance phase,
        #   and on a staircase the target that matters is the CENTRE LINE, not the
        #   robot's accidental starting offset. NaN = keep the old capture behaviour.
        self.laty = argf("--laty", float("nan"))
        # --latsign: lx sign convention. Measured 2026-11-17 with the default +1 the
        #   drift GREW (y 0.47 -> 0.72) while the hold was active, which is what a
        #   wrong-sign P controller does. -1 flips it. Verify before trusting either.
        self.latsign = argf("--latsign", 1.0)
        self.latmax = argf("--latmax", 0.35)
        self.yaw = argf("--yaw", 0.0)
        # --gait: /control_input command number. GaitManager.cpp:54 does
        #   gait_list_[command - 2], and gait.info "list" is
        #   [0]stance [1]trot [2]standing_trot [3]flying_trot [4]pace [5]standing_pace
        #   [6]dynamic_walk [7]static_walk [8]amble [9]lindyhop [10]skipping [11]pawup
        # so command = index + 2:  3=trot (default), 8=dynamic_walk, 9=static_walk.
        self.gait = int(argf("--gait", 3.0))
        # --latyaw: STEER back to the centre line with a yaw-rate command instead of
        # strafing. Measured 2026-11-17: lateral strafe (--lathold) either under-corrects
        # (dy -0.98/+0.65 -> off a 1 m staircase -> fall, 2 of 3 runs) or, cranked to 2.0,
        # eats the command authority needed to climb and the robot stalls at the riser.
        # Steering is how path-following is normally done and does not fight the gait.
        # Sign: TargetManager does cmdGoal[3] = -rx*targetRotationVelocity and
        # target_yaw = yaw + cmdGoal[3]*T, so rx>0 turns CW (toward -y) -> rx = +k*y_err.
        # --latkd: DAMPING on the lateral hold. The MPC regulates lateral VELOCITY, not
        # lateral POSITION (TargetManager: targetPose(1) = currentPose(1) + cmd*T), so any
        # sideways disturbance integrates as a random walk. MEASURED 2026-11-17 over ~15
        # runs: every traverse had |dy| < 0.05 m, every failure |dy| > 0.35 m -- the robot
        # drifts off the 1 m-wide staircase. Pure P either under-corrects or, at k=2.0,
        # saturates and stalls at the riser; adding damping lets a modest gain hold the
        # line without fighting the gait. vy is differentiated from /odom in the WORLD
        # frame to avoid any twist-frame ambiguity.
        self.latkd = argf("--latkd", 0.0)
        self._y_prev = None
        self._t_prev = None
        self._vy = 0.0
        self.latyaw = argf("--latyaw", 0.0)
        self.rxmax = argf("--rxmax", 0.35)
        self.pub = self.create_publisher(Inputs, "/control_input", 10)
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.y = None
        self.y0 = None            # centre-line captured at trot onset
        self.t0 = time.time()
        self.phase = ""
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz
        self.get_logger().info(
            f"drive_ocs2: stand {self.stand}s -> trot ly={self.speed}, "
            f"gait_cmd={self.gait} lat kp={self.lathold} kd={self.latkd} "
            f"target={'capture' if self.laty != self.laty else self.laty}")

    def _update_vy(self, y, t):
        """Differentiate lateral position in the WORLD frame (low-passed)."""
        if self._y_prev is not None and self._t_prev is not None:
            dt = t - self._t_prev
            if dt > 1e-3:
                self._vy = 0.8 * self._vy + 0.2 * ((y - self._y_prev) / dt)
                self._y_prev, self._t_prev = y, t
        else:
            self._y_prev, self._t_prev = y, t

    def _odom(self, m):
        self.y = m.pose.pose.position.y
        self._update_vy(self.y, time.time())

    def tick(self):
        t = time.time() - self.t0
        m = Inputs()
        if t < self.stand:
            m.command = 2; m.ly = 0.0; m.lx = 0.0; m.rx = 0.0; m.ry = 0.0
            ph = "STAND"
        else:
            if self.y0 is None and self.y is not None:
                self.y0 = self.y if self.laty != self.laty else self.laty
            r = min(1.0, (t - self.stand) / 1.5)       # ramp forward speed
            lx = 0.0
            if self.lathold > 0 and self.y is not None and self.y0 is not None:
                err = self.y - self.y0                 # +err = drifted +y
                # P on cross-track error + D on lateral velocity (see --latkd above)
                cmd = self.lathold * err + self.latkd * self._vy
                lx = max(-self.latmax, min(self.latmax, self.latsign * cmd))
            m.command = self.gait
            m.ly = float(self.speed * r)
            m.lx = float(lx)
            rx = self.yaw
            if self.latyaw > 0.0 and self.y is not None and self.y0 is not None:
                rx += max(-self.rxmax, min(self.rxmax, self.latyaw * (self.y - self.y0)))
            m.rx = float(rx * r)
            m.ry = 0.0
            ph = "TROT"
        if ph != self.phase:
            self.phase = ph
            self.get_logger().info(f"[t={t:.1f}] -> {ph}")
        self.pub.publish(m)
        if self.dur > 0 and t > self.dur:
            # Send STANCE before exiting. The controller latches the LAST control_inputs_,
            # so simply shutting down leaves ly=speed applied and the robot trots away
            # unattended (observed 2026-11-17: it walked 5.6 m past the staircase between
            # runs, invalidating the next measurement).
            stop = Inputs(); stop.command = 2
            stop.ly = 0.0; stop.lx = 0.0; stop.rx = 0.0; stop.ry = 0.0
            for _ in range(10):
                self.pub.publish(stop)
                time_mod.sleep(0.02)
            self.get_logger().info("done (stance sent)"); rclpy.shutdown()


def main():
    rclpy.init()
    try:
        rclpy.spin(Drive())
    except Exception:
        pass


if __name__ == "__main__":
    main()
