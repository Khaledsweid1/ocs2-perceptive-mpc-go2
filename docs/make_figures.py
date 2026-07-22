#!/usr/bin/env python3
"""make_figures.py — regenerate the README diagrams (no ROS/sim needed).

Outputs into docs/figures/:
  architecture.png   the perceptive NMPC + WBC control pipeline (headline figure)
  dataflow.png       the ROS 2 / DDS node + topic graph of the running system
  fixes.png          the four bring-up fixes that got it walking on rough terrain

Run:  conda run -n env_mujoco python3 docs/make_figures.py
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figures")
os.makedirs(OUT, exist_ok=True)

# ---- palette -----------------------------------------------------------------
C_PLANT = "#2b3a55"   # sim / plant
C_PERC  = "#1b7f5c"   # perception (green — matches the RViz steppable regions)
C_MPC   = "#b5410a"   # nonlinear MPC
C_WBC   = "#8a5a00"   # whole-body control
C_EST   = "#4a4a4a"   # estimator
C_EDGE  = "#20242c"
C_TXT   = "#ffffff"


def box(ax, x, y, w, h, text, color, sub=None, fs=11):
    p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.06",
                       linewidth=1.6, edgecolor=C_EDGE, facecolor=color, zorder=3)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h / 2 + (0.05 if sub else 0), text, ha="center", va="center",
            color=C_TXT, fontsize=fs, fontweight="bold", zorder=4)
    if sub:
        ax.text(x + w / 2, y + h / 2 - 0.16, sub, ha="center", va="center",
                color="#e8e8e8", fontsize=fs - 3, zorder=4)


def arrow(ax, p0, p1, color=C_EDGE, style="-|>", lw=2.0, rad=0.0, ls="-"):
    a = FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=16, lw=lw,
                        color=color, connectionstyle=f"arc3,rad={rad}",
                        linestyle=ls, zorder=2)
    ax.add_patch(a)


# ============================================================ architecture.png
def fig_architecture():
    fig, ax = plt.subplots(figsize=(11.5, 6.6))
    ax.set_xlim(0, 12); ax.set_ylim(-0.7, 6.9); ax.axis("off")
    ax.text(6, 6.62, "OCS2 Perceptive Nonlinear-MPC Locomotion Pipeline (Unitree Go2)",
            ha="center", va="center", fontsize=14, fontweight="bold", color="#111")

    # top perception lane
    box(ax, 0.4, 4.7, 2.4, 1.0, "Elevation Map", C_PERC,
        "grid_map  (5 Hz)")
    box(ax, 3.3, 4.7, 2.8, 1.0, "Convex Plane\nDecomposition", C_PERC,
        "steppable regions")
    box(ax, 6.6, 4.7, 2.6, 1.0, "Convex Region\nSelector", C_PERC,
        "per-foot polytopes")

    # MPC core
    box(ax, 3.3, 2.6, 3.6, 1.4, "Nonlinear MPC", C_MPC,
        "SLQ / multiple-shooting  •  100 Hz", fs=12)
    ax.text(5.1, 2.42, "friction cone · swing clearance (SDF) · foot-placement constraints",
            ha="center", va="center", fontsize=7.5, color="#7a2e05")

    # estimator + WBC + plant
    box(ax, 0.4, 2.7, 2.3, 1.2, "State\nEstimator", C_EST, "linear KF")
    box(ax, 7.5, 2.6, 2.0, 1.4, "Whole-Body\nControl", C_WBC, "hierarchical QP")
    box(ax, 9.9, 2.6, 1.8, 1.4, "Go2 Plant", C_PLANT, "unitree_mujoco\n(DDS)", fs=11)
    box(ax, 3.3, 0.5, 3.6, 1.0, "Optimized State + Input Trajectory", C_MPC,
        "base pose/twist, contact forces, gait", fs=10)

    # arrows: perception chain
    arrow(ax, (2.8, 5.2), (3.3, 5.2), C_PERC)
    arrow(ax, (6.1, 5.2), (6.6, 5.2), C_PERC)
    arrow(ax, (7.9, 4.7), (5.6, 4.0), C_PERC, rad=-0.15)   # regions -> MPC
    # estimator -> MPC
    arrow(ax, (2.7, 3.3), (3.3, 3.3), C_EST)
    # MPC -> traj -> WBC
    arrow(ax, (5.1, 2.6), (5.1, 1.5), C_MPC)
    arrow(ax, (6.9, 1.0), (8.5, 2.6), C_WBC, rad=-0.2)
    ax.text(6.9, 1.75, "reference", fontsize=8, color="#555", rotation=32)
    # WBC -> plant
    arrow(ax, (9.5, 3.3), (9.9, 3.3), C_WBC)
    ax.text(9.7, 3.55, "τ", fontsize=11, color="#111", fontweight="bold")
    # plant -> estimator (feedback)
    arrow(ax, (10.8, 2.6), (10.8, 0.25), C_PLANT)
    arrow(ax, (10.8, 0.25), (1.55, 0.25), C_PLANT)
    arrow(ax, (1.55, 0.25), (1.55, 2.7), C_PLANT)
    ax.text(6.0, 0.05, "joint pos/vel, IMU, contacts  (state feedback, 500 Hz)",
            ha="center", fontsize=8.5, color="#333")
    # plant -> elevation (terrain sensing) — routed above the boxes so nothing overlaps
    arrow(ax, (10.8, 4.0), (10.8, 6.25), C_PERC, ls="--")
    arrow(ax, (10.8, 6.25), (1.6, 6.25), C_PERC, ls="--")
    arrow(ax, (1.6, 6.25), (1.6, 5.7), C_PERC, ls="--")
    ax.text(6.1, 5.98, "terrain height  (perception feedback)", ha="center",
            fontsize=8.5, color="#1b7f5c")

    # legend
    leg = [Line2D([0], [0], color=C_PERC, lw=6, label="Perception (green = steppable)"),
           Line2D([0], [0], color=C_MPC, lw=6, label="Nonlinear MPC (this project's focus)"),
           Line2D([0], [0], color=C_WBC, lw=6, label="Whole-body control"),
           Line2D([0], [0], color=C_PLANT, lw=6, label="Plant / feedback")]
    ax.legend(handles=leg, loc="upper center", fontsize=8.5, framealpha=0.95,
              bbox_to_anchor=(0.5, -0.02), ncol=4)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "architecture.png"), dpi=150, bbox_inches="tight",
                facecolor="white")
    plt.close(fig)
    print("wrote architecture.png")


# ================================================================ dataflow.png
def fig_dataflow():
    fig, ax = plt.subplots(figsize=(11.5, 5.4))
    ax.set_xlim(0, 12); ax.set_ylim(0, 5.6); ax.axis("off")
    ax.text(6, 5.35, "Running System — ROS 2 (Jazzy) nodes & DDS topics",
            ha="center", fontsize=14, fontweight="bold", color="#111")

    box(ax, 0.3, 3.6, 2.6, 1.1, "unitree_mujoco", C_PLANT, "Go2 plant  (DDS, domain 1)")
    box(ax, 0.3, 1.6, 2.6, 1.1, "terrain_elevation\n_pub.py", C_PERC, "synthetic elevation")
    box(ax, 4.0, 3.4, 3.0, 1.4, "ocs2_quadruped\n_controller", C_MPC, "NMPC + WBC + KF")
    box(ax, 4.0, 1.4, 3.0, 1.2, "convex_plane\n_decomposition", C_PERC, "planar_terrain")
    box(ax, 8.1, 3.5, 1.9, 1.2, "drive_ocs2.py", C_EST, "commands +\nlateral hold")
    box(ax, 8.1, 1.5, 1.9, 1.1, "viz_helper.py", C_PERC, "green regions")
    box(ax, 10.2, 2.5, 1.5, 1.3, "RViz2", "#333c4a", "heightmap +\nregions")

    def lab(x, y, t, c="#333"):
        ax.text(x, y, t, fontsize=7.6, color=c, ha="center", style="italic")

    arrow(ax, (2.9, 4.15), (4.0, 4.1), C_PLANT)
    lab(3.45, 4.32, "rt/lowstate")
    arrow(ax, (4.0, 3.7), (2.9, 4.0), C_MPC, rad=0.25)
    lab(3.4, 3.55, "rt/lowcmd (τ)", "#7a2e05")
    arrow(ax, (1.6, 3.6), (1.6, 2.7), C_PERC)
    lab(2.55, 3.15, "samples scene")
    arrow(ax, (2.9, 2.1), (4.0, 2.0), C_PERC)
    lab(3.45, 2.28, "elevation_map_raw")
    arrow(ax, (5.5, 2.6), (5.5, 3.4), C_PERC)
    lab(6.35, 3.0, "planar_terrain")
    arrow(ax, (8.1, 3.9), (7.0, 3.9), C_EST)
    lab(7.5, 4.12, "/control_input")
    arrow(ax, (5.5, 4.8), (8.6, 4.55), C_EST, rad=-0.2, ls="--")
    lab(7.0, 4.9, "/odom")
    arrow(ax, (5.5, 1.4), (8.1, 1.4), C_PERC, rad=-0.12)
    lab(6.8, 1.15, "boundaries")
    arrow(ax, (10.0, 2.1), (10.6, 2.5), C_PERC)
    arrow(ax, (7.0, 4.0), (10.2, 3.3), "#333c4a", rad=-0.15, ls="--")
    lab(9.0, 3.95, "tf / markers")

    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "dataflow.png"), dpi=150, bbox_inches="tight",
                facecolor="white")
    plt.close(fig)
    print("wrote dataflow.png")


# =================================================================== fixes.png
def fig_fixes():
    fig, ax = plt.subplots(figsize=(11.5, 5.6))
    ax.set_xlim(0, 12); ax.set_ylim(0, 5.8); ax.axis("off")
    ax.text(6, 5.55, "Bring-up Fixes — from segfault-on-trot to walking on rough terrain",
            ha="center", fontsize=13.5, fontweight="bold", color="#111")

    items = [
        ("1  ABI rebuild", "#2b3a55",
         "ros2-control apt 4.45.2 upgrade broke the\nJul-07 build → segfault in on_init.",
         "rm -rf build/ install/ of the 3 pkgs, then\nrebuild (incremental relink is silently stale)."),
        ("2  SDF empty-guard", "#1b7f5c",
         "Flat map → SDF builds 0 z-slices → data_[-1]\nout-of-bounds → SIGSEGV in the MPC thread on\nfirst trot (FootCollision constraint).",
         "grid_map_sdf un-ignored + getDistanceAt/\ngradient guard data_.empty()  →  step\nclearance keeps working, no crash."),
        ("3  swing height", "#b5410a",
         "0.08 m swing feet clipped the ~5 cm risers.",
         "task.info swingHeight 0.08 → 0.15 m\n(src + install copies)."),
        ("4  lateral hold", "#8a5a00",
         "Robot slid sideways off the narrow stairs\n(y drifted to −1.1 m).",
         "drive_ocs2.py reads /odom y, commands lx to\nhold the start centre-line (y ±0.2 m)."),
    ]
    x0 = [0.3, 6.15]; y0 = [2.9, 0.35]
    for i, (title, col, prob, fix) in enumerate(items):
        x = x0[i % 2]; y = y0[i // 2]
        w, h = 5.55, 2.35
        p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.03,rounding_size=0.05",
                           linewidth=1.5, edgecolor=col, facecolor="#f6f7f9", zorder=2)
        ax.add_patch(p)
        ax.add_patch(FancyBboxPatch((x, y + h - 0.55), w, 0.55,
                     boxstyle="round,pad=0.0,rounding_size=0.05",
                     linewidth=0, facecolor=col, zorder=3))
        ax.text(x + 0.2, y + h - 0.28, title, ha="left", va="center", color="white",
                fontsize=12, fontweight="bold", zorder=4)
        ax.text(x + 0.22, y + h - 1.15, "problem", fontsize=8, color="#b00", fontweight="bold")
        ax.text(x + 0.22, y + h - 1.5, prob, fontsize=8.6, color="#222", va="top")
        ax.text(x + 0.22, y + 0.72, "fix", fontsize=8, color="#070", fontweight="bold")
        ax.text(x + 0.22, y + 0.55, fix, fontsize=8.6, color="#222", va="top")

    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fixes.png"), dpi=150, bbox_inches="tight",
                facecolor="white")
    plt.close(fig)
    print("wrote fixes.png")


if __name__ == "__main__":
    fig_architecture()
    fig_dataflow()
    fig_fixes()
    print("figures ->", OUT)
