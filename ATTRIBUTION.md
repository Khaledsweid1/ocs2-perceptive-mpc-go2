# Attribution & Citations

This repository is **not** a from-scratch controller. It is a set of **bring-up
patches, launch/driver tooling, and documentation** on top of an existing
open-source perceptive-MPC stack, which in turn implements a published academic
method. This file records exactly what is borrowed, from where, and how to cite
it, so that nothing here is presented as original that is not.

## 1. The method (cite this first)

The nonlinear-MPC controller that this repository configures, patches, and runs
is the perceptive whole-body NMPC of **Grandia et al. (2023)**. The convex
plane-decomposition / steppable-region perception it consumes is from the same
line of work.

> R. Grandia, F. Jenelten, S. Yang, F. Farshidian, and M. Hutter,
> **"Perceptive Locomotion Through Nonlinear Model-Predictive Control,"**
> *IEEE Transactions on Robotics*, vol. 39, no. 5, pp. 3402–3421, 2023.
> doi: [10.1109/TRO.2023.3275384](https://doi.org/10.1109/TRO.2023.3275384) ·
> [arXiv:2208.08373](https://arxiv.org/abs/2208.08373)

```bibtex
@article{grandia2023perceptive,
  author  = {Grandia, Ruben and Jenelten, Fabian and Yang, Shaohui and
             Farshidian, Farbod and Hutter, Marco},
  title   = {Perceptive Locomotion Through Nonlinear Model-Predictive Control},
  journal = {IEEE Transactions on Robotics},
  volume  = {39},
  number  = {5},
  pages   = {3402--3421},
  year    = {2023},
  doi     = {10.1109/TRO.2023.3275384}
}
```

## 2. The optimal-control toolbox

The MPC is solved with the **OCS2** toolbox (SLQ / multiple-shooting, auto-diff
dynamics).

> F. Farshidian and others, **OCS2: An Open-Source Library for Optimal Control
> of Switched Systems.** <https://github.com/leggedrobotics/ocs2>

```bibtex
@misc{ocs2,
  author = {Farshidian, Farbod and others},
  title  = {{OCS2}: An Open Source Library for Optimal Control of Switched Systems},
  howpublished = {\url{https://github.com/leggedrobotics/ocs2}}
}
```

## 3. The elevation-map library

Terrain is represented with **grid_map** (ANYbotics).

> P. Fankhauser and M. Hutter, **"A Universal Grid Map Library: Implementation
> and Use Case for Rough Terrain Navigation,"** in *Robot Operating System (ROS)
> – The Complete Reference (Vol. 1)*, Springer, 2016.
> <https://github.com/ANYbotics/grid_map> (BSD-3-Clause)

## 4. The ROS 2 implementation we patched

The runnable ROS 2 (Jazzy) controller, hardware interface, and Go2 description
come from **legubiao/quadruped_ros2_control** and its OCS2 port
**legubiao/ocs2_ros2**. Our `patches/` apply on top of specific upstream commits
(recorded in `patches/UPSTREAM_COMMITS.txt`).

- `legubiao/quadruped_ros2_control` — Apache-2.0 — <https://github.com/legubiao/quadruped_ros2_control>
- `legubiao/ocs2_ros2` — <https://github.com/legubiao/ocs2_ros2>

## 5. What in THIS repository is original

Authored here (Apache-2.0, see `LICENSE`):

- **`patches/`** — the source changes that fix the perceptive controller and get
  it to walk on rough terrain (see the README "What we changed" section). These
  are *diffs against upstream*, not copies of upstream files.
- **`tools/`** — all the Python nodes and launch/config/rviz files
  (`drive_ocs2.py`, `terrain_elevation_pub.py`, `synthetic_odom.py`,
  `sim_state_*.py`, `viz_helper.py`, `capture_perception.py`,
  `plot_perception.py`, the two `*.launch.py`, the two `*.yaml`, the `.rviz`).
- **`docs/`** — the guide, the figure-generation scripts, and the figures.

Nothing in `patches/` or `tools/` reproduces upstream source verbatim; where a
patch shows upstream context lines (the unchanged lines around a change, as any
`git diff` does), those lines remain the property of their respective upstream
project under that project's license.
