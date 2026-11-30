#!/usr/bin/env python3
"""analyze_footholds.py — is the stair failure in foothold PLANNING or in EXECUTION?

Listens to the live controller and compares, per leg:
  NOMINAL  foothold  (/foot_placement ns "Nominal Footholds")  = raw velocity heuristic
  PLANNED  foothold  (/foot_placement ns "Projections")         = snapped into the convex region
  ACTUAL   foot position at contact (analytic Go2 FK from /joint_states + /odom)

and reports whether each sits on a real stair tread top. Cage staircase levels are
0.00 / 0.08 / 0.16 / 0.24 / 0.32 m, so a foothold that is NOT within ~2 cm of one of
those is hanging over a riser/edge.

Readout:
  PLANNING bad  -> planned z scattered off the tread levels, or planned == nominal
                   (projection not actually snapping), or planned outside the footprint.
  EXECUTION bad -> planned z lands on tread tops but ACTUAL contact z does not, and/or
                   the horizontal planned->actual error is large.

Usage (ROS sourced):  python3 analyze_footholds.py [seconds]
"""
import sys
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from visualization_msgs.msg import MarkerArray
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
LEVELS = np.array([0.00, 0.08, 0.16, 0.24, 0.32])   # cage staircase tread tops
TOL = 0.025                                          # "on a tread" tolerance [m]
BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=1)

# Go2 leg geometry (URDF, see CLAUDE.md): hip mounts +-[0.1934, 0.0465],
# thigh y-offset 0.0955, thigh and calf links 0.213 each.
HX, HY, DY, L1, L2 = 0.1934, 0.0465, 0.0955, 0.213, 0.213
LEGS = ["FL", "FR", "RL", "RR"]
SGN = {"FL": (+1, +1), "FR": (+1, -1), "RL": (-1, +1), "RR": (-1, -1)}  # (x, y)
# ocs2 getRGB(): blue, orange, yellow, purple -> legs 0..3 (feet_color_map_)
# exact values from ocs2 VisualizationColors.cpp getRGB()
COLOR_OF_LEG = {"FL": (0.0000, 0.4470, 0.7410),    # blue
                "FR": (0.8500, 0.3250, 0.0980),    # orange
                "RL": (0.9290, 0.6940, 0.1250),    # yellow
                "RR": (0.4940, 0.1840, 0.5560)}    # purple


def foot_in_base(leg, q0, q1, q2):
    """Analytic FK: hip roll about x, thigh + calf pitch about y."""
    sx, sy = SGN[leg]
    x = -L1 * math.sin(q1) - L2 * math.sin(q1 + q2)
    zl = -L1 * math.cos(q1) - L2 * math.cos(q1 + q2)
    d = sy * DY
    y = d * math.cos(q0) - zl * math.sin(q0)
    z = d * math.sin(q0) + zl * math.cos(q0)
    return np.array([sx * HX + x, sy * HY + y, z])


def quat_to_R(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)],
        [2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)]])


def on_tread(z):
    return bool(np.min(np.abs(LEVELS - z)) <= TOL)


class A(Node):
    def __init__(self):
        super().__init__("analyze_footholds")
        self.base_p = None
        self.base_R = None
        self.q = {}
        self.planned = []       # (x,y,z) of the imminent planned foothold, per sample
        self.nominal = []
        self.contacts = {l: [] for l in LEGS}   # actual contact positions
        self.foot_z_min = {l: 9.9 for l in LEGS}
        self.pairs = []         # (planned, actual) at contact, for the same leg
        self.last_planned = {}  # leg -> planned xyz (nearest upcoming)
        self.fk_check = []
        self.prev_z = {}
        self.airborne = {l: True for l in LEGS}
        self.lowest = {l: 9.9 for l in LEGS}
        self.planned_at_td = {}
        self.create_subscription(MarkerArray, "/foot_placement", self.cb_fp, 1)
        self.create_subscription(JointState, "/joint_states", self.cb_js, BE)
        self.create_subscription(Odometry, "/odom", self.cb_odom, BE)

    def cb_odom(self, m):
        p = m.pose.pose.position
        o = m.pose.pose.orientation
        self.base_p = np.array([p.x, p.y, p.z])
        self.base_R = quat_to_R(o.w, o.x, o.y, o.z)

    def cb_fp(self, m):
        best = {}   # leg -> (alpha, xyz) ; highest alpha == imminent stance phase
        for mk in m.markers:
            if mk.ns == "Projections" and len(mk.points) >= 1:
                pt = mk.points[0]
                v = (pt.x, pt.y, pt.z)
                self.planned.append(v)
                leg = self.leg_of_color(mk.color)
                if leg is not None:
                    a = mk.color.a
                    if leg not in best or a > best[leg][0]:
                        best[leg] = (a, np.array(v))
            elif mk.ns == "Nominal Footholds":
                q = mk.pose.position
                self.nominal.append((q.x, q.y, q.z))
        for leg, (_, v) in best.items():
            self.last_planned[leg] = v

    @staticmethod
    def leg_of_color(c):
        """feet_color_map_ = {blue, orange, yellow, purple} for legs 0..3."""
        for leg, (r, g, b) in COLOR_OF_LEG.items():
            if abs(c.r - r) < 0.03 and abs(c.g - g) < 0.03 and abs(c.b - b) < 0.03:
                return leg
        return None

    def cb_js(self, m):
        if self.base_p is None:
            return
        for n, v in zip(m.name, m.position):
            self.q[n] = v
        for leg in LEGS:
            try:
                q0 = self.q[f"{leg}_hip_joint"]
                q1 = self.q[f"{leg}_thigh_joint"]
                q2 = self.q[f"{leg}_calf_joint"]
            except KeyError:
                return
            fb = foot_in_base(leg, q0, q1, q2)
            fw = self.base_p + self.base_R @ fb
            self.fk_check.append(fw[2])
            # TOUCHDOWN EVENT detection. The previous version flagged every sample within
            # 15 mm of a decaying running minimum, which fired ~2460x/s and compared
            # stance samples against FUTURE footholds -- the 377 mm "error" was an artifact.
            # A touchdown is: the foot was descending, is now essentially not descending,
            # and is low. One event per swing, latched until the foot lifts again.
            prev = self.prev_z.get(leg)
            self.prev_z[leg] = fw[2]
            if prev is None:
                continue
            vz = fw[2] - prev
            if self.airborne[leg]:
                if vz > -2e-4 and fw[2] < self.lowest[leg] + 0.02:
                    self.airborne[leg] = False          # touchdown
                    self.contacts[leg].append(fw.copy())
                    pl = self.planned_at_td.get(leg)
                    if pl is not None:
                        self.pairs.append((pl.copy(), fw.copy()))
                self.lowest[leg] = min(self.lowest[leg], fw[2])
            else:
                if fw[2] > self.lowest[leg] + 0.04:     # lifted off again
                    self.airborne[leg] = True
                    self.lowest[leg] = fw[2]
                    # latch the plan that was standing at liftoff for this leg
                    if leg in self.last_planned:
                        self.planned_at_td[leg] = self.last_planned[leg].copy()


def pct(n, d):
    return (100.0 * n / d) if d else float("nan")


rclpy.init()
a = A()
t0 = a.get_clock().now().nanoseconds * 1e-9
while rclpy.ok():
    rclpy.spin_once(a, timeout_sec=0.1)
    if a.get_clock().now().nanoseconds * 1e-9 - t0 > DUR:
        break

print("\n================ FOOTHOLD DIAGNOSIS ================")
if a.fk_check:
    fz = np.array(a.fk_check)
    print(f"FK sanity: foot world z  min={fz.min():+.3f}  median={np.median(fz):+.3f}  "
          f"max={fz.max():+.3f}   (min should sit near a tread top, not far below 0)")
else:
    print("FK sanity: NO joint_states/odom received -- cannot compute actual feet")

P = np.array(a.planned) if a.planned else np.zeros((0, 3))
N = np.array(a.nominal) if a.nominal else np.zeros((0, 3))
print(f"\nPLANNED footholds (projected into a convex region): n={len(P)}")
if len(P):
    ok = sum(on_tread(z) for z in P[:, 2])
    print(f"  z range {P[:,2].min():+.3f} .. {P[:,2].max():+.3f}")
    print(f"  on SOME flat level (0/8/16/24/32 cm, floor included): "
          f"{ok}/{len(P)} = {pct(ok,len(P)):.1f}%")
    # The floor beside the staircase is itself a valid convex region at z=0, so "on a
    # flat level" is NOT the same as "on the staircase". Separate them.
    instair = (np.abs(P[:, 1]) <= 0.50) & (P[:, 0] >= 1.00) & (P[:, 0] <= 2.40)
    raised = P[:, 2] > 0.04
    print(f"  inside the staircase footprint (x 1.00-2.40, |y|<0.50): "
          f"{instair.sum()}/{len(P)} = {pct(instair.sum(),len(P)):.1f}%")
    print(f"  on a RAISED tread (z>4 cm, i.e. actually on a step): "
          f"{raised.sum()}/{len(P)} = {pct(raised.sum(),len(P)):.1f}%")
    print(f"  |y| max = {np.abs(P[:,1]).max():.3f} m   (staircase footprint is +-0.50)")
    off = np.sum(np.abs(P[:, 1]) > 0.50)
    print(f"  planned OUTSIDE the footprint: {off}/{len(P)} = {pct(off,len(P)):.1f}%")
if len(N) and len(P):
    k = min(len(N), len(P))
    d = np.linalg.norm(P[:k, :2] - N[:k, :2], axis=1)
    print(f"\nPROJECTION effect (planned vs nominal, horizontal): mean={d.mean()*1000:.0f} mm "
          f"max={d.max()*1000:.0f} mm")
    print("  ~0 would mean the projection is NOT moving the foothold (planning inert)")

print(f"\nACTUAL contacts detected per leg: " +
      "  ".join(f"{l}={len(a.contacts[l])}" for l in LEGS))
allc = [c for l in LEGS for c in a.contacts[l]]
if allc:
    C = np.array(allc)
    okc = sum(on_tread(z) for z in C[:, 2])
    print(f"  contact z range {C[:,2].min():+.3f} .. {C[:,2].max():+.3f}")
    print(f"  ON a tread top: {okc}/{len(C)} = {pct(okc,len(C)):.1f}%")
if a.pairs:
    e = np.array([np.linalg.norm(p[:2] - q[:2]) for p, q in a.pairs])
    ez = np.array([abs(p[2] - q[2]) for p, q in a.pairs])
    print(f"\nPLANNED -> ACTUAL at contact: n={len(e)}  horiz mean={e.mean()*1000:.0f} mm "
          f"p95={np.percentile(e,95)*1000:.0f} mm   vert mean={ez.mean()*1000:.0f} mm")
print("""
READ IT LIKE THIS
  planned ON-tread % LOW            -> PLANNING: the projection is choosing bad footholds
  planned ON-tread % HIGH but
    actual ON-tread % LOW, or
    planned->actual error LARGE     -> EXECUTION: the plan is fine, tracking is not
  projection effect ~0 mm           -> the convex-region snap is inert (planning never applied)
====================================================""")
