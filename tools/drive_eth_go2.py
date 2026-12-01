#!/usr/bin/env python3
"""drive_eth_go2.py — non-interactive driver for ETH's switched-model perceptive MPC.

ETH ships only KEYBOARD command nodes (ModeSequenceKeyboard,
TargetTrajectoriesKeyboardPublisher), which cannot be scripted or swept. This publishes the
same two topics directly, so a run is repeatable.

Topic namespace is "anymal" regardless of robot: QuadrupedMpcNode.cpp and
QuadrupedDummyNode.cpp both hardcode robotName="anymal", so a Go2 MPC still listens there.

STATE LAYOUT (from task.info initialRobotState and PoseCommandToCostDesiredRos):
  [0:3] euler XYZ (roll,pitch,yaw)   [3:6] position xyz   [6:9] angular vel
  [9:12] linear vel                  [12:24] joint angles
MODE NUMBERS are a {LF,RF,LH,RH} contact bitmask, STANCE=15 (MotionPhaseDefinition.h).
"""
import argparse, math, sys, time
import rclpy
from rclpy.node import Node
from ocs2_msgs.msg import ModeSchedule, MpcTargetTrajectories, MpcState, MpcInput, MpcObservation

GAITS = {  # name: (modeSequence, switchingTimes) — ETH's own gait.info values
    "stance":       ([15],                      [0.0, 1.0]),
    "trot":         ([9, 6],                    [0.0, 0.35, 0.70]),
    "dynamic_walk": ([13, 5, 7, 14, 10, 11],    [0.0, 0.2, 0.3, 0.5, 0.7, 0.8, 1.0]),
}

class Driver(Node):
    def __init__(self, a):
        super().__init__("eth_go2_driver")
        self.a = a
        self.obs = None
        self.create_subscription(MpcObservation, "anymal_mpc_observation", self._obs, 1)
        self.pub_gait = self.create_publisher(ModeSchedule, "anymal_mpc_mode_schedule", 1)
        self.pub_tgt = self.create_publisher(MpcTargetTrajectories, "anymal_mpc_target", 1)
        self.t0 = time.time()
        self.gait_sent = False
        self.x0 = self.y0 = self.yaw0 = 0.0
        self.t_start = 0.0
        self.rec = open(a.log, "w") if a.log else None
        if self.rec:
            # mode is the {LF,RF,LH,RH} contact bitmask; state is
            # [euler(3), position(3), omega(3), v(3), joints(12)]
            self.rec.write("time,mode," + ",".join(
                ["roll","pitch","yaw","px","py","pz","wx","wy","wz","vx","vy","vz"] +
                ["q%d" % i for i in range(12)]) + "\n")
        self.create_timer(0.1, self._tick)

    def _obs(self, m):
        self.obs = m
        # Record the observation stream OURSELVES. The dummy node's QuadrupedLogger only
        # flushes on a clean destructor, and every walking run so far was killed before it
        # did -- so gait quality went unmeasured. This path cannot be lost to a signal.
        if self.rec is not None:
            s = list(m.state.value)
            self.rec.write("%.4f,%d,%s\n" % (m.time, m.mode,
                           ",".join("%.6f" % v for v in s)))

    def _tick(self):
        if self.obs is None:
            return
        el = time.time() - self.t0
        # hold stance for --stand seconds, then switch gait once
        if not self.gait_sent and el > self.a.stand:
            seq, sw = GAITS[self.a.gait]
            msg = ModeSchedule()
            msg.event_times = [float(x) for x in sw]
            msg.mode_sequence = [int(x) for x in seq]
            self.pub_gait.publish(msg)
            self.gait_sent = True
            # LATCH the reference origin when the gait starts. The first version set the
            # target to "current pose + v*T" every cycle, which re-anchors the reference to
            # wherever the robot has drifted -- so lateral error is never penalised and drift
            # integrates as a random walk. MEASURED on the cage staircase: 4.2 m of lateral
            # drift, i.e. it walked AROUND the staircase instead of up it. ETH does not do
            # this: generate2DExtrapolatedBaseReference integrates position from a FIXED
            # initialState, which is what makes the base-position cost able to hold a line.
            s0 = list(self.obs.state.value)
            self.x0, self.y0, self.yaw0 = s0[3], s0[4], s0[2]
            self.t_start = self.obs.time
            self.get_logger().info(
                f"gait -> {self.a.gait} modes={seq} times={sw}; "
                f"reference origin latched at x={self.x0:.3f} y={self.y0:.3f} yaw={self.yaw0:.3f}")
        if not self.gait_sent:
            return
        s = list(self.obs.state.value)
        t = self.obs.time
        T = self.a.horizon
        # Integrate the reference from the LATCHED origin along the LATCHED heading, so
        # lateral and heading error both stay in the cost. --free-yaw restores the old
        # drift-following behaviour for an A/B.
        yaw = s[2] if self.a.free_yaw else self.yaw0
        d_now = self.a.vx * (t - self.t_start)
        d_tgt = d_now + self.a.vx * T
        cx, sy_ = math.cos(yaw), math.sin(yaw)
        nx, ny = self.x0 + d_now * cx, self.y0 + d_now * sy_
        tx, ty = self.x0 + d_tgt * cx, self.y0 + d_tgt * sy_
        tgt = MpcTargetTrajectories()
        tgt.time_trajectory = [t, t + T]
        for k in (0, 1):
            st = MpcState()
            v = list(s)
            v[0] = 0.0; v[1] = 0.0; v[2] = yaw
            v[3] = nx if k == 0 else tx
            v[4] = ny if k == 0 else ty
            v[5] = self.a.height
            v[6] = v[7] = v[8] = 0.0
            v[9] = self.a.vx; v[10] = 0.0; v[11] = 0.0
            st.value = [float(x) for x in v]
            tgt.state_trajectory.append(st)
            inp = MpcInput(); inp.value = [0.0] * 24
            tgt.input_trajectory.append(inp)
        self.pub_tgt.publish(tgt)

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--gait", default="trot", choices=list(GAITS))
    p.add_argument("--vx", type=float, default=0.3)
    p.add_argument("--height", type=float, default=0.32)
    p.add_argument("--horizon", type=float, default=1.0)
    p.add_argument("--stand", type=float, default=3.0)
    p.add_argument("--dur", type=float, default=40.0)
    p.add_argument("--log", default="/tmp/eth_go2_traj.csv")
    p.add_argument("--free-yaw", action="store_true",
                   help="follow the measured yaw instead of the latched one (old behaviour)")
    a = p.parse_args()
    rclpy.init()
    n = Driver(a)
    t_end = time.time() + a.dur
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.rec: n.rec.flush(); n.rec.close()
    n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
