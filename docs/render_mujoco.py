#!/usr/bin/env python3
"""render_mujoco.py — offscreen MuJoCo render of the Go2 on the rough scene the
perceptive MPC walks over. Produces an authentic (not diagrammatic) figure.

Outputs docs/figures/go2_rough_terrain.png .
Run:  MUJOCO_GL=egl conda run -n env_mujoco python3 docs/render_mujoco.py
"""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figures")
os.makedirs(OUT, exist_ok=True)

SCENE = "/home/kna23/unitree_mujoco/unitree_robots/go2/scene_rough_varied_print.xml"
if not os.path.exists(SCENE):
    SCENE = "/home/kna23/unitree_mujoco/unitree_robots/go2/scene_rough_varied.xml"

STAND = np.array([0, 0.9, -1.8] * 4)  # per-leg hip/thigh/calf standing pose (qpos[7:])

m = mujoco.MjModel.from_xml_path(SCENE)
W, H = 1600, 1000
m.vis.global_.offwidth = W
m.vis.global_.offheight = H
d = mujoco.MjData(m)

# Static clean standing pose approaching the staircase (first feature x~2.1).
# No simulation -> the robot stays perfectly upright; we drop the base so the
# lowest foot just rests on the flat lead-in ground.
BASE_XY = [1.4, 0.0]
d.qpos[3:7] = [1, 0, 0, 0]
d.qpos[7:] = STAND
foot_geoms = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
              for n in ("FL", "FR", "RL", "RR")]
foot_geoms = [g for g in foot_geoms if g >= 0]
z = 0.40
d.qpos[:3] = [BASE_XY[0], BASE_XY[1], z]
mujoco.mj_forward(m, d)
if foot_geoms:
    min_foot_z = min(d.geom_xpos[g][2] for g in foot_geoms)
    z += 0.020 - min_foot_z          # rest lowest foot ~2 cm above ground
    d.qpos[:3] = [BASE_XY[0], BASE_XY[1], z]
    mujoco.mj_forward(m, d)

# camera: 3/4 view looking along the course
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [2.0, 0.0, 0.15]
cam.distance = 2.7
cam.azimuth = 128
cam.elevation = -20

opt = mujoco.MjvOption()
opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 0

r = mujoco.Renderer(m, height=H, width=W)
r.update_scene(d, camera=cam, scene_option=opt)
img = r.render()
mpimg.imsave(os.path.join(OUT, "go2_rough_terrain.png"), img)
print("wrote go2_rough_terrain.png", img.shape, "scene:", os.path.basename(SCENE))
