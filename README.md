# OCS2 Perceptive Nonlinear-MPC on the Unitree Go2

Bring-up **patches, tooling, and documentation** that get an OCS2 **perceptive
nonlinear-model-predictive-control (NMPC)** locomotion stack to stand, trot, and
engage rough terrain on the **Unitree Go2** in the `unitree_mujoco` DDS simulator,
under **ROS 2 Jazzy** — with live RViz visualization of the elevation map and the
green convex *steppable* regions.

> ⚠️ **This is not a from-scratch controller.** The NMPC method is
> **Grandia et al., *Perceptive Locomotion Through Nonlinear Model-Predictive
> Control*, IEEE T-RO 2023** ([DOI](https://doi.org/10.1109/TRO.2023.3275384)),
> solved with the [OCS2](https://github.com/leggedrobotics/ocs2) toolbox and run
> through [legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control).
> This repo contributes the **fixes and tooling** that made that stack run on the
> Go2 on rough terrain. Everything borrowed is credited in
> **[ATTRIBUTION.md](ATTRIBUTION.md)** and **[NOTICE](NOTICE)**; please cite the
> paper (see [Citing](#citing)).

<p align="center">
  <img src="docs/figures/rviz_perception.png" width="70%"
       alt="RViz: Go2 on the staircase, elevation heightmap, green convex steppable regions"><br>
  <em>Live RViz capture of the running pipeline: the Go2 on the staircase, the
  <code>grid_map</code> elevation heightmap, and the convex plane-decomposition
  <strong>steppable regions in green</strong>.</em>
</p>

---

## What it is

A model-based, perception-aware locomotion controller for the Go2:

1. an **elevation map** of the terrain (`grid_map`),
2. a **convex plane decomposition** into flat, steppable polygonal regions,
3. an **OCS2 nonlinear MPC** that optimizes base motion, gait, and contact forces
   subject to the friction cone, a **signed-distance-field swing-clearance**
   constraint, and per-foot placement in the steppable regions,
4. a **whole-body controller (hierarchical QP)** that turns the MPC reference into
   joint torques, closed on the plant at 500 Hz.

<p align="center">
  <img src="docs/figures/architecture.png" width="92%" alt="Control pipeline">
</p>

The plant is the [`unitree_mujoco`](https://github.com/unitreerobotics/unitree_mujoco)
Go2 simulator over Unitree's DDS interface, so the same controller can later drive
the physical robot.

<p align="center">
  <img src="docs/figures/go2_rough_terrain.png" width="66%"
       alt="Go2 in MuJoCo on the rough course"><br>
  <em>The MuJoCo rough course (<code>scene_rough_varied.xml</code>): flat lead-in,
  a staircase, a rock field, ramps — the terrain the perception + NMPC handle.</em>
</p>



## Perception, verified

The elevation → convex-decomposition pipeline can be checked **independently of the
controller and the sim**. `tools/terrain_elevation_pub.py` synthesizes the elevation
map by ray-casting the MuJoCo scene, the OCS2 convex-plane-decomposition node
segments it, and `tools/capture_perception.py` + `tools/plot_perception.py` render
the result. The figure below is real output on `scene_rough_varied.xml` with the
robot parked on the staircase:

<p align="center">
  <img src="docs/figures/perception_rough.png" width="96%"
       alt="Perception: elevation heightmap, convex regions, elevation profile"><br>
  <em>Left: elevation heightmap + green steppable-region boundaries + robot.
  Middle: convex plane-decomposition segmentation. Right: elevation profile along
  the robot centre-line (the staircase up to 0.25 m, then two bumps).</em>
</p>

---

## Repository layout

```
patches/         our source changes as git diffs (+ the exact upstream commits they apply to)
tools/           the ROS 2 nodes, launch files, configs, and RViz layout we authored
  drive_ocs2.py            FSM/velocity driver with lateral hold
  terrain_elevation_pub.py synthetic elevation source (ray-casts a MuJoCo scene)
  synthetic_odom.py        fake /odom to run perception without the controller/sim
  sim_state_udp.py/_ros.py DDS-sim ground-truth -> ROS bridge (mirror the robot in RViz)
  viz_helper.py            recolor the convex regions green (/boundaries_green)
  capture_perception.py    snapshot the live perception pipeline to an npz
  plot_perception.py       render that snapshot to a figure
  launch/  config/  rviz/
docs/            the guide, figure-generation scripts, and figures
scripts/setup.sh clone upstream at the right commits, apply patches, drop tooling in
```

## Reconstruct the workspace

Prerequisites: **Ubuntu 24.04 + ROS 2 Jazzy**, `colcon`, and the OCS2/quadruped
build dependencies (see [`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)).

```bash
git clone https://github.com/Khaledsweid1/ocs2-perceptive-mpc-go2.git
cd ocs2-perceptive-mpc-go2
./scripts/setup.sh ~/ocs2_ws          # clones upstream @ pinned commits, applies patches/, copies tooling
cd ~/ocs2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install        # first build is long
source install/setup.bash
```

## Build & run

Order matters — **start the sim first**, then the controller, then drive it.

```bash
# 1. plant: unitree_mujoco Go2 on the rough scene (domain 1 / lo, DISPLAY=:1)
cd ~/unitree_mujoco/simulate/build
DISPLAY=:1 ./unitree_mujoco -r go2 -s scene_rough_varied.xml

# 2. controller + perception + RViz (green regions auto-start). Wait for "MRT initialized".
ros2 launch ~/ocs2_ws/perceptive_mujoco.launch.py \
     scene:=/abs/path/to/scene_rough_varied.xml rviz:=true

# 3. drive: 8 s stance, then trot forward with lateral hold
python3 ~/ocs2_ws/drive_ocs2.py --stand=8 --speed=0.4
```

Notes
- **Do not** `export ROS_DOMAIN_ID=1` in your shell — the launch handles the sim link.
- Spawner *“Failed to acquire lock”* → stale lock:
  `rm ~/.ros/locks/ros2-control-controller-spawner.lock`.
- Perception only (no controller/sim needed):
  `ros2 launch ~/ocs2_ws/perception_viz.launch.py scene:=/abs/scene_rough_varied.xml`.



## Citing

If you use this work, **please cite the method** (and the OCS2 toolbox), not just
this repository. Full list and BibTeX in [ATTRIBUTION.md](ATTRIBUTION.md).

```bibtex
@article{grandia2023perceptive,
  author  = {Grandia, Ruben and Jenelten, Fabian and Yang, Shaohui and
             Farshidian, Farbod and Hutter, Marco},
  title   = {Perceptive Locomotion Through Nonlinear Model-Predictive Control},
  journal = {IEEE Transactions on Robotics},
  volume  = {39}, number = {5}, pages = {3402--3421}, year = {2023},
  doi     = {10.1109/TRO.2023.3275384}
}
```

## License & credits

Original work here (`patches/`, `tools/`, `docs/`) is released under
**Apache-2.0** ([LICENSE](LICENSE)). It builds on, and does not relicense, the
upstream projects it patches — **[OCS2](https://github.com/leggedrobotics/ocs2)**
(BSD-3), **[grid_map](https://github.com/ANYbotics/grid_map)** (BSD-3),
**[legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)**
(Apache-2.0), and **[legubiao/ocs2_ros2](https://github.com/legubiao/ocs2_ros2)**.
See **[ATTRIBUTION.md](ATTRIBUTION.md)** and **[NOTICE](NOTICE)**.

Thanks to the ETH Zürich / Robotic Systems Lab authors of the perceptive-NMPC
method and the OCS2 toolbox, to ANYbotics for `grid_map`, and to **legubiao** for
the ROS 2 port that made this practical.
