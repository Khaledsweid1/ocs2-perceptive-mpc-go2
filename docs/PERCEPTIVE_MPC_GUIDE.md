# OCS2 Perceptive MPC for the Unitree Go2 — Launch & Usage Guide

This workspace (`~/ocs2_ws`) is the **model-based OCS2 nonlinear-MPC + whole-body-control**
stack for the Unitree Go2, of the same lineage as Grandia et al., *Perceptive Locomotion
through Nonlinear MPC* (IEEE T-RO 2023). It is kept as a **baseline / comparison / backup**
controller alongside the digital-twin RL-MPC (`~/dt_mpc_ws`). Both drive the **same** Go2 in
the **same** `unitree_mujoco` DDS simulator, so results are directly comparable.

Built on: [`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)
+ [`ocs2_ros2`](https://github.com/legubiao/ocs2_ros2) + `plane_segmentation_ros2`
(convex plane decomposition). ROS 2 **Jazzy**.

---

## 0. 2026-07-16 fixes + default config (walks on rough terrain, green convex viz)

Everything below is now baked into source/config, so a fresh launch reproduces it. Details in
memory `project_ocs2_perceptive_fixed.md`.

1. **ros2-control apt upgrade to 4.45.2** (2026-07-16 14:23) broke the ABI vs the 2026-07-07 build →
   segfault in `HardwareUnitree::on_init`. Rebuild `hardware_unitree_sdk2`, `controller_common`,
   `ocs2_quadruped_controller`. GOTCHA: colcon incremental rebuild is silently STALE (fast relink,
   no recompile) — must `rm -rf build/<pkg> install/<pkg>` then rebuild.
2. **Trot crashed the MPC thread** in `FootCollisionConstraint`→`SignedDistanceField::getDistanceAt`.
   ROOT CAUSE: `calculateSignedDistanceField` builds no z-slices for a FLAT map → empty `data_` →
   `data_[-1]` SIGSEGV (robot starts on flat). FIX: `grid_map_sdf` un-ignored (removed COLCON_IGNORE)
   + `SignedDistanceField` guards `data_.empty()` (workspace lib overrides apt static lib). With that
   guard, `PerceptiveLeggedInterface.cpp` keeps `enableCollision=true` (helps step clearance),
   `enablePlacement=false` (inert/over-constrains).
3. **swingHeight 0.08 → 0.15** in `go2_description/config/ocs2/task.info` (steps clear the risers).
4. **Lateral hold** in `drive_ocs2.py` (reads `/odom` y, commands `lx`) keeps it centered on stairs.
5. **Green convex viz**: launch auto-starts `viz_helper.py` (recolor regions → `/boundaries_green`);
   `perceptive_viz.rviz` = flat gray heightmap + green steppable regions.

Run order matters: **sim FIRST**, then the launch; drive with `drive_ocs2.py` (command 2 stand → 3
trot). Do NOT `export ROS_DOMAIN_ID=1`. Result: stands, trots straight to the staircase, engages the
first steps (base z 0.35→0.55, stays centered) but does NOT climb the full staircase — OCS2 fixed-
trot locomotion ceiling on discrete ~5 cm steps (use the RL policy controller for real stair climbing).

## 1. Status — what is verified working (2026-07-15)

| Part | Status |
|---|---|
| OCS2 NMPC + WBC controller loads & activates on the Go2 | ✅ verified |
| Robot **stands** under OCS2 stance (MPC holds base at ~0.34–0.39 m) | ✅ verified |
| Robot **trots forward** at **~0.32 m/s** (flat, `unitree_mujoco` sim) | ✅ verified (ground truth) |
| Kalman-filter state estimator | ✅ active |
| Command interface (`/control_input`: FSM + gaits + velocity) | ✅ verified |
| **Perception pipeline** (elevation → convex decomposition → `planar_terrain`) | ✅ working @ 5 Hz (see §6) |
| **Perceptive controller** loads & runs on the Go2 (bugs fixed) | ✅ loads/runs/stands |
| Perceptive **forward walking** (foot placement) | ⚠️ over-constrained — needs Go2 gait tuning (see §6) |

The **flat/blind OCS2 MPC is fully functional** and is the controller to use for comparison.
The perceptive terrain path is code-complete in the controller but the **elevation-map source
is not wired** (upstream marks the perceptive demo as TODO) — §6 explains exactly what remains.

---

## 2. What's in the pipeline (packages)

```
OCS2 optimizer      ocs2_core / ocs2_ddp / ocs2_sqp / ocs2_ipm / ocs2_mpc / ocs2_oc
                    ocs2_centroidal_model / ocs2_pinocchio_interface / ocs2_qp_solver
solvers             hpipm_colcon, blasfeo_colcon, qpoases_colcon
legged formulation  ocs2_legged_robot (+ _ros)
controller          ocs2_quadruped_controller   ← the ros2_control plugin (FSM + WBC + estimator + perceptive/)
perception          convex_plane_decomposition (+ _ros, _msgs), grid_map_filters_rsl
robot               go2_description   (URDF + config/ocs2/{task,gait,reference}.info)
hardware (plant)    hardware_unitree_sdk2   ← talks DDS to unitree_mujoco (sim) or the real robot
commands            keyboard_input, joystick_input   (publish control_input_msgs/Inputs)
```

**Data flow (flat MPC):**
```
unitree_mujoco (DDS: rt/lowstate, rt/lowcmd)
   └─ hardware_unitree_sdk2  ──▶  ros2_control_node (1 kHz)
                                     └─ ocs2_quadruped_controller (500 Hz)
                                          ├─ Kalman estimator → observation
                                          ├─ OCS2 NMPC thread (SQP/DDP, ~1 s horizon)
                                          └─ WBC → joint torque/pos/vel → rt/lowcmd
   /control_input (command int + lx/ly/rx/ry)  ──▶  FSM + GaitManager + TargetManager
```

---

## 3. Build (only if not already built — it is built now)

```bash
cd ~/ocs2_ws
source /opt/ros/jazzy/setup.bash
export CMAKE_PREFIX_PATH="/opt/unitree_robotics:$CMAKE_PREFIX_PATH"
colcon build --symlink-install            # full build is long (OCS2 + CppAD codegen)
# or a single package:  colcon build --packages-select ocs2_quadruped_controller
```
The first run auto-generates CppAD dynamics libraries into `~/ocs2_cpp_ad/go2/` (already present).

---

## 4. Run — flat MPC in simulation (VERIFIED RECIPE)

Use **three terminals**. The plant is the same `unitree_mujoco` C++ sim as the DT-MPC.

**Terminal 1 — the plant (Go2 in MuJoCo, DDS domain 1 / lo):**
```bash
cd ~/unitree_mujoco/simulate/build && DISPLAY=:1 ./unitree_mujoco -r go2 -s scene_flat.xml
```
> The sim's `~/unitree_mujoco/simulate/config.yaml` must be `robot: "go2"`, `domain_id: 1`,
> `interface: "lo"` (it is).

**Terminal 2 — the OCS2 controller (+ RViz):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ocs2_ws/install/setup.bash
ros2 launch ocs2_quadruped_controller mujoco.launch.py pkg_description:=go2_description
```
Wait for `MRT initialized. MPC thread started` and `Activating controllers: [ ocs2_quadruped_controller ]`.
The robot loads and holds. (Ignore the `Failed to set threads priority` / FIFO-RT warnings —
harmless without sudo RT scheduling.)

**Terminal 3 — drive it.** Two options:

*(a) Keyboard (interactive):*
```bash
source /opt/ros/jazzy/setup.bash && source ~/ocs2_ws/install/setup.bash
ros2 run keyboard_input keyboard_input
# number keys select FSM/gait, W/S/A/D + I/K/J/L move
```

*(b) Publish the command topic directly (scriptable — what was used to verify):*
```bash
# stand up under OCS2 (gait[0] = stance)
ros2 topic pub -r 20 /control_input control_input_msgs/msg/Inputs \
  '{command: 2, lx: 0.0, ly: 0.0, rx: 0.0, ry: 0.0}'
# trot forward at full commanded speed (gait[1] = trot, ly = forward)
ros2 topic pub -r 20 /control_input control_input_msgs/msg/Inputs \
  '{command: 3, lx: 0.0, ly: 1.0, rx: 0.0, ry: 0.0}'
```

---

## 5. The command interface (`/control_input`, `control_input_msgs/msg/Inputs`)

`int32 command`, `float32 lx, ly, rx, ry`.

**`command` → FSM / gait** (gait = `command − 2` index into `gait.info`):

| command | effect |
|---|---|
| 1 | PASSIVE (damping / stop) |
| 2 | OCS2 + gait[0] = **stance** (stand & hold) |
| 3 | OCS2 + gait[1] = **trot**  ← normal walking |
| 4 | standing_trot · 5 flying_trot · 6 pace · 7 standing_pace |
| 8 | dynamic_walk · 9 static_walk · 10 amble · 11 lindyhop · 12 skipping |

**Velocity axes** (scaled by `reference.info`: `targetDisplacementVelocity=0.5 m/s`,
`targetRotationVelocity=1.57 rad/s`):

| axis | maps to |
|---|---|
| `ly` | forward velocity (`+` = forward) |
| `lx` | lateral velocity (`+lx` = right → `-ly` internally) |
| `rx` | yaw rate |
| `ry` | (base yaw target term) |

So **`command: 3, ly: 1.0`** = trot forward at 0.5 m/s target.

**Safety:** the OCS2 state runs a `safety_checker`; on failure it drops to PASSIVE
(`Safety check failed, stopping the controller`).

---

## 6. Perceptive (terrain-aware) mode — WIRED UP (2026-07-15)

The full perception pipeline is now built and running. Enable it with the controller
parameter **`enable_perceptive`** (in `robot_control_perceptive.yaml`).

**The complete perceptive pipeline (all live):**
```
terrain_elevation_pub.py  ──▶  /elevation_mapping/elevation_map_raw   (grid_map, odom frame, 5 Hz)
   (synthetic elevation source; samples the scene terrain, follows /odom)
                              ──▶  convex_plane_decomposition_ros_node   (plane segmentation, ~3.6 ms)
                              ──▶  /convex_plane_decomposition_ros/planar_terrain   (convex regions, 5 Hz)
                              ──▶  ocs2_quadruped_controller (enable_perceptive:=true)
                                     └─ PlanarTerrainReceiver → perceptive MPC (foot placement on convex regions)
```

### Launch it (one command + the sim)
```bash
# terminal 1 — plant
cd ~/unitree_mujoco/simulate/build && DISPLAY=:1 ./unitree_mujoco -r go2 -s scene_flat.xml
# terminal 2 — perceptive controller + terrain pipeline (elevation pub + convex node)
source /opt/ros/jazzy/setup.bash && source ~/ocs2_ws/install/setup.bash
ros2 launch ~/ocs2_ws/perceptive_mujoco.launch.py                 # flat elevation
#   for rough terrain the elevation source samples a MuJoCo scene:
ros2 launch ~/ocs2_ws/perceptive_mujoco.launch.py scene:=/path/to/scene_rough.xml
# terminal 3 — drive (command 2 = stance, 3 = trot; ly = forward)
ros2 topic pub -r 20 /control_input control_input_msgs/msg/Inputs '{command: 3, ly: 0.35}'
```
New files (all in `~/ocs2_ws/`): `terrain_elevation_pub.py` (elevation source),
`perceptive_convex.yaml` (convex node params), `robot_control_perceptive.yaml`
(controller config with `enable_perceptive: true`), `perceptive_mujoco.launch.py`.

### Fixes applied to make it run on the Go2 (were upstream ANYmal-only)
1. **`grid_map_msgs` rebuilt** against the installed Fast-CDR 2.2.5 — the apt binary's
   fastrtps typesupport crashed on `serialize` (`src/grid_map_src/grid_map_msgs`, built
   in the ws so the overlay fixes both C++ and Python nodes). **Required** for any node
   that sends a grid_map.
2. **`PerceptiveLeggedInterface.cpp`** — (a) collision links `LF/RF/LH/RH_calf` →
   `FL/FR/RL/RR_calf` (Go2 naming); (b) the sphere/SDF geometry model is now built from a
   dedicated `getPinocchioInterfaceFromUrdfFile(urdf, FreeFlyer)` (the base interface didn't
   store the URDF, so the geometry model couldn't be rebuilt → the controller wouldn't load).

### Status — WALKING (2026-07-15)
| | |
|---|---|
| Perception pipeline (elevation → convex → planar_terrain) | ✅ live, 5 Hz, ~3.6 ms segmentation |
| Perceptive MPC solve / WBC solve | ✅ **7 ms** / **0.3 ms** — real-time, healthy |
| **Blind OCS2 MPC**: stand + trot on the Go2 | ✅ **stands 0.39 m, trots ~0.30 m/s, z rock-solid, 0 falls** |
| **Perceptive OCS2 MPC** (flat): stand + trot | ✅ **stands 0.39 m, trots ~0.28 m/s (11 m in 40 s), z rock-solid, 0 falls** |
| **Perceptive OCS2 MPC** (rough `scene_rough_varied`): traverse the course | ✅ **crossed x 1→18 m in 70 s (~0.25 m/s), base height adapts to terrain (z 0.39↔0.46), 0 falls / 0 crashes** |
| Foothold-region constraints (FootPlacement / FootCollision) | ⚠️ OFF by default (over-constrain the Go2 → crouch; WIP). `ENABLE_FOOT_PLACEMENT=1` to experiment |

**Running it with the viewer (flat then rough)** — sim + controller both on `DISPLAY=:1`:
```bash
# FLAT: sim shows the MuJoCo window; launch brings up RViz + elevation(flat) + convex node
( cd ~/unitree_mujoco/simulate/build && DISPLAY=:1 ./unitree_mujoco -r go2 -s scene_flat.xml & )
DISPLAY=:1 ros2 launch ~/ocs2_ws/perceptive_mujoco.launch.py
# ROUGH: same, but point BOTH the sim and the elevation source at the rough scene
( cd ~/unitree_mujoco/simulate/build && DISPLAY=:1 ./unitree_mujoco -r go2 -s scene_rough_varied.xml & )
DISPLAY=:1 ros2 launch ~/ocs2_ws/perceptive_mujoco.launch.py \
    scene:=/home/kna23/unitree_mujoco/unitree_robots/go2/scene_rough_varied.xml
# drive (either): stand, then trot forward
ros2 topic pub -r20 /control_input control_input_msgs/msg/Inputs '{command: 2}'          # stand
ros2 topic pub -r30 /control_input control_input_msgs/msg/Inputs '{command: 3, ly: 0.5}' # trot fwd
```
**Rough-terrain fixes (2026-07-15):** (1) the elevation source needs `mujoco` in the ROS2 Python
(`pip install --user --break-system-packages mujoco`; the node also appends the user site-path since
the launch subprocess strips it); (2) `PerceptiveLeggedReferenceManager` now `isInside`-guards the
`gridMap.atPosition` calls (walking past the finite map edge threw `out_of_range` and killed the MPC
thread); (3) `terrain_elevation_pub.py` accepts only **static-terrain** ray hits (`geom_bodyid==0`) —
the downward ray was hitting the robot's own body at the centre cells, corrupting the base-z
reference and collapsing the robot. CAVEAT: no heading feedback → the path curves in y over long runs
(y drifts ~4 m over 17 m forward); add a yaw-hold shim (`rx` cmd) for straight-line runs.

Both controllers now stand up from the folded spawn and trot forward continuously. **What made it
walk** (four fixes, all in the build — see the log below for how each was isolated):
1. **Gait-scheduled contact for the estimator** (`contact_from_gait: true`): `unitree_mujoco` has no
   foot-force sensors, so the Kalman filter never detected contact and its base-velocity estimate
   drifted while moving → WBC QP infeasible → fall. Gating leg-odometry on the gait schedule fixes it.
2. **Stand-up phase in `StateOCS2`**: the sim spawns the robot folded (z=0.117) and OCS2 has no
   get-up state. A position-PD ramp (`kp=80`, to the nominal stance) lifts the robot before the MPC
   engages, so the (now-accurate) estimator + OCP start from a feasible standing pose.
3. **Two perceptive segfault guards**: skip the terrain reference until the map is populated
   (startup race), and null-check the planar region in `ConvexRegionSelector` (a foot outside all
   regions returned a null `regionPtr` → SIGSEGV).
4. **Foothold constraints off by default**: they structurally over-constrain the smaller Go2 and
   crouch the base even at very soft penalties; the terrain-based base height/pitch adaptation (the
   main perceptive benefit) stays on.

### How the walk failure was root-caused (2026-07-15) — it was the state estimator, not the OCP

The earlier "the perceptive OCP loses support / crouches at trot onset" conclusion was **WRONG** —
it was an artifact of a broken test harness in which `command=2` never reached the FSM (the robot
just sat in PASSIVE and flopped to z≈0.12, which was mis-read as an MPC crouch). With a corrected
harness (sustain `command=2`, poll for "Initial policy has been received"), the profiling is
unambiguous:

- The perceptive MPC **stands the robot at 0.39 m**, **solves in 7.2 ms** (max 12.1), keeps
  `zMpc≈0.34` and cycles gait `mode` 15→9→6. It is **healthy** — not frozen, not slow.
- The WBC solves in **0.23 ms**. Also healthy.
- On `command=3` the robot advances briefly then collapses; the logs show `[Legged Controller]
  Safety check failed` and qpOASES `Maximum number of working set recalculations performed`
  (the WBC QP goes **infeasible**), then it flops.
- **The blind OCS2 MPC fails IDENTICALLY** through the same harness (stands at 0.41, then collapses
  with the same qpOASES failure, drifting *backwards* under a forward command). So the walk failure
  is **not perceptive-specific** — it is shared controller/sim-integration.

**Why the WBC QP goes infeasible during trot = the state estimator drifts:**
1. `unitree_mujoco` publishes **no foot force** — `go2.xml` has **zero** touch/force sensors and the
   sim bridge never sets `LowState.foot_force`, so `foot_force ≡ 0`.
2. The default estimator is **`linear_kalman`**, which **gates its leg-odometry velocity update on
   foot contact detected from `foot_force`**. With force always 0 it never sees a contact → base
   **velocity estimate drifts** as soon as the robot moves → the WBC receives a garbage
   `measured_rbd_state_` → QP infeasible → fall. Standing survives because drift is slow at rest.
3. It stands at all only because Kalman is **blind to true height** (assumes nominal ~0.3) — the sim
   actually **spawns the robot folded at z=0.117** (verified: static, no controller) and this OCS2
   FSM has **no get-up state**, so the wrong-but-nominal estimate accidentally drives a stand-up.
4. `ground_truth` estimation IS wired (needs `estimator_type/odom_name/odom_interfaces`, and the
   sim publishes true pose/vel via `rt/sportmodestate`), but it honestly reports the folded
   z=0.117 start → the get-up-less OCP cannot recover → no initial policy. So it is left on
   `linear_kalman`.

**Instrumentation added (kept in the build):** `[MPC-PROF]` in `CtrlComponent.cpp` (MPC-thread
`advanceMpc` timing every 20 solves) and `[WBC-PROF]` in `StateOCS2.cpp` (WBC timing + mode + zMpc
every 200 cycles). Both print as WARN.

**The fix is state-estimation / sim integration, NOT the perceptive OCP.** Options, in order of
cleanliness:
- **Give the estimator real contact.** Either (a) add MuJoCo touch sensors to `go2.xml` **and**
  patch the `unitree_mujoco` bridge to publish `LowState.foot_force` (correct, but edits the C++
  sim), or (b) modify `KalmanFilterEstimate` to derive the contact flag from the **gait schedule /
  foot kinematics** instead of force (edits the OCS2 estimator; keeps the working stand-up). Either
  removes the walk-time velocity drift and should let both blind and perceptive trot.
- **Spawn the robot standing** (apply the `home` keyframe, z=0.27) so `ground_truth` estimation is
  usable end-to-end; then a get-up-less OCP starts from a feasible pose.

**FIX APPLIED (option b) — gait-scheduled contact for the estimator (2026-07-15, in the build).**
`StateEstimateBase` gained `setExternalContactFlag()`; `updateContact()` uses it when set;
`CtrlComponent::updateState()` sets it from
`getSwitchedModelReferenceManagerPtr()->getContactFlags(observation_.time)` when the new
`contact_from_gait: true` param is on (default OFF → real hardware with foot-force sensors is
unaffected; enabled in `robot_control_perceptive.yaml`). This gives the Kalman filter the intended
stance feet, so its leg-odometry velocity update runs and **the base velocity no longer drifts** —
the correct fix for the trot collapse. (The WBC contacts were already correct — they come from the
MPC `planned_mode`, not the estimator.)

**Then — the collapsed spawn (SOLVED with a stand-up phase).** With the estimator accurate, it
correctly reports the sim's spawn pose (`unitree_mujoco` starts the go2 folded at **z=0.117**; this
OCS2 FSM has **no get-up state**), so the first MPC solve couldn't stabilize from a collapsed pose.
Fixed by a **position-PD stand-up ramp in `StateOCS2`** (`enter()` captures the folded pose, `run()`
ramps to the nominal stance `kp=80,kd=3.5` over ~2 s via `standUpStep()`, then calls
`ctrl_component_->init()` to start the MPC from the standing pose). `checkChange()` skips the safety
check during the ramp. This is self-contained in `ocs2_ws` (no sim recompile).

**Then — the perceptive segfaults (SOLVED with guards).** Once standing, the perceptive MPC crashed
(SIGSEGV) dereferencing terrain: (a) `modifyReferences` now falls back to the base (flat) reference
until the gridMap has a valid `smooth_planar` layer (startup race), and (b) `ConvexRegionSelector`
now null-checks the planar region (a foot outside all regions returns a null `regionPtr`).

**Then — the perceptive crouch (SOLVED by defaulting the foothold constraints off).** With terrain
flowing and no crash, the perceptive robot still crouched at stance. Ablation proved the
**FootPlacement and FootCollision constraints** each individually cause it — even at very soft
penalties (mu=1e-4) — so it is a *structural* over-constraint of the smaller Go2 (the half-plane/SDF
values are large), not penalty stiffness. They are now **OFF by default** (`ENABLE_FOOT_PLACEMENT=1`
to opt in); the terrain-based base height/pitch adaptation stays on, so the controller is still
meaningfully perceptive on slopes/stairs.

**Bottom line:** **both the blind and the perceptive OCS2 MPC now stand up and trot on the Go2**
(~0.25–0.31 m/s, z rock-solid at 0.39 m, zero falls, MPC 7 ms / WBC 0.3 ms). The remaining WIP is the
fine-grained **foothold-region constraint** (foot selection on convex regions) which needs its
polygon/precomputation math re-derived for the Go2 before it can be re-enabled — that is the one
genuinely "research-port" piece; everything else works.

### CuPy / real hardware
`elevation_mapping_cupy` (GPU depth-camera mapping) is the right elevation source for the
**real Go2** (it has a depth camera; this machine has an RTX 4060). It is **not** useful in
this sim (no simulated depth sensor), which is why the synthetic `terrain_elevation_pub.py`
is used here. Switch to CuPy only for hardware deployment.

---

## 7. Using it to compare against the DT-MPC (`~/dt_mpc_ws`)

Both controllers drive the **same** `unitree_mujoco` Go2 sim (DDS domain 1 / lo), so:
- Run **one** controller at a time against the **same** `scene_flat.xml` (or a rough scene).
- Compare: distance/speed, base stability, joint/torque usage, and — for your thesis —
  **constraint satisfaction** and terrain capability.
- This stack = *model-based reduced-order MPC with a fixed gait*; your DT-MPC = *RL policy
  rolled out in a full-physics twin + trajectory-optimization shield*. That contrast is the
  comparison your thesis makes.

Do **not** run both controllers at once — they would both publish `rt/lowcmd` and fight.

---

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| Controller never activates / hangs | Start the `unitree_mujoco` sim **first**, then the launch |
| `Failed to set threads priority` / FIFO-RT warning | Harmless (no sudo RT). For best timing: `sudo setup` RT sched |
| Robot falls immediately | Send `command: 2` (stance) before `command: 3` (trot) |
| Nothing moves on trot | Check `/control_input` is being published continuously; `ly` sets forward speed |
| DDS not connecting | Sim and controller must share domain 1 / `lo`; don't use `rmw_cyclonedds` for ROS (fastrtps default is fine) |
| Robot drifts sideways / turns | velocity axes: `ly`=forward, `lx`=lateral, `rx`=yaw |

---

## 9. Key paths

```
~/ocs2_ws/                                                     this workspace
  src/ocs2_ros2/                                               OCS2 core + convex_plane_decomposition
  src/quadruped_ros2_control/                                  controllers + descriptions + hardware
    controllers/ocs2_quadruped_controller/                     the MPC controller (FSM, WBC, estimator, perceptive/)
      launch/{mujoco,gazebo,elevation_mapping}.launch.py
    descriptions/unitree/go2_description/config/ocs2/          task.info, gait.info, reference.info
    descriptions/unitree/go2_description/config/robot_control.yaml   controller manager + rates
~/ocs2_cpp_ad/go2/                                             auto-generated CppAD dynamics libs
~/unitree_mujoco/simulate/build/unitree_mujoco                 the plant (shared with dt_mpc_ws)
```

---

*Verified 2026-07-15: flat OCS2 MPC — Go2 stands and trots at 0.32 m/s in `unitree_mujoco`.
Perceptive mode present but requires an elevation-map source to be terrain-aware.*
