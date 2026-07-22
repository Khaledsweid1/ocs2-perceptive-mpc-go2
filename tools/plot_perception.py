#!/usr/bin/env python3
"""plot_perception.py — render /tmp/perception_capture.npz into a figure.

Three panels:
  (1) top-down elevation heightmap + convex-region boundary polylines + robot
  (2) top-down convex segmentation (region labels)
  (3) side profile: elevation along the robot's center line (y=0) vs x
Shows whether the perception pipeline (elevation -> convex plane decomposition) is producing
sensible convex regions on the rough terrain, independent of the MPC.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import cm

d = np.load("/tmp/perception_capture.npz")
Z = d["elev_Z"]
cx, cy, res, n = float(d["cx"]), float(d["cy"]), float(d["res"]), int(d["n"])
half = n * res / 2.0
xmin, xmax, ymin, ymax = cx - half, cx + half, cy - half, cy + half
robot = d["robot"]
nb = int(d["n_bounds"])

# display transform: M[j, n-1-i] = Z[i,j]  -> imshow(origin='upper', extent=[xmin,xmax,ymin,ymax])
M = Z[::-1, :].T

fig, ax = plt.subplots(1, 3, figsize=(19, 6.2))

# ---- panel 1: heightmap + region boundaries ----
im0 = ax[0].imshow(M, origin="upper", extent=[xmin, xmax, ymin, ymax],
                   cmap="terrain", aspect="equal")
for k in range(nb):
    bx, by = d[f"bx_{k}"], d[f"by_{k}"]
    ax[0].plot(bx, by, "-", color="lime", lw=2.4, alpha=0.95,
               label="steppable region" if k == 0 else None)
    ax[0].fill(bx, by, color="lime", alpha=0.18)
ax[0].plot(robot[0], robot[1], "o", color="magenta", ms=13, mec="k", mew=1.4, label="robot")
ax[0].set_title(f"Steppable convex regions (GREEN) on the stairs\n"
                f"{nb} steppable regions, z max {Z.max():.2f} m")
ax[0].set_xlabel("world x [m]"); ax[0].set_ylabel("world y [m]")
ax[0].legend(loc="upper right")
fig.colorbar(im0, ax=ax[0], fraction=0.046, pad=0.04, label="elevation [m]")

# ---- panel 2: segmentation labels ----
if "seg_Z" in d:
    S = d["seg_Z"]
    Sm = S[::-1, :].T.astype(float)
    # unlabeled cells are often a large negative / NaN; mask non-finite and extreme
    Sm = np.where(np.isfinite(Sm), Sm, np.nan)
    im1 = ax[1].imshow(Sm, origin="upper", extent=[xmin, xmax, ymin, ymax],
                       cmap="tab20", aspect="equal", interpolation="nearest")
    for k in range(nb):
        ax[1].plot(d[f"bx_{k}"], d[f"by_{k}"], "-", color="k", lw=0.8, alpha=0.6)
    ax[1].plot(robot[0], robot[1], "o", color="magenta", ms=13, mec="k", mew=1.4)
    ax[1].set_title(f"Convex plane decomposition\nsegmentation layer '{str(d['seg_name'])}'")
    ax[1].set_xlabel("world x [m]"); ax[1].set_ylabel("world y [m]")
    fig.colorbar(im1, ax=ax[1], fraction=0.046, pad=0.04, label="region id")
else:
    ax[1].text(0.5, 0.5, "no segmentation layer", ha="center", transform=ax[1].transAxes)

# ---- panel 3: side profile along y=0 ----
# center column: j with world y nearest 0  -> j0 = round((cy+half-0)/res - 0.5)
j0 = int(round((cy + half) / res - 0.5))
j0 = min(max(j0, 0), n - 1)
xs = cx + half - (np.arange(n) + 0.5) * res  # x for each row i
profile = Z[:, j0]
order = np.argsort(xs)
ax[2].plot(xs[order], profile[order], "-", color="tab:blue", lw=2)
ax[2].fill_between(xs[order], 0, profile[order], color="tab:blue", alpha=0.25)
ax[2].axvline(robot[0], color="magenta", ls="--", lw=1.5, label=f"robot x={robot[0]:.1f}")
ax[2].set_title("Elevation profile along robot center line (y=0)")
ax[2].set_xlabel("world x [m]"); ax[2].set_ylabel("elevation [m]")
ax[2].grid(alpha=0.3); ax[2].legend()

fig.suptitle("Perceptive-MPC PERCEPTION check on scene_rough_varied.xml "
             "(elevation map -> convex plane decomposition)", fontsize=13, y=1.02)
fig.tight_layout()
fig.savefig("/tmp/perception_rough.png", dpi=110, bbox_inches="tight")
print("saved /tmp/perception_rough.png")
