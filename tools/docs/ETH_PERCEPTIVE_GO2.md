# ETH's perceptive NMPC, running on the Go2 (2026-12-01)

## The thing that was missed for months

**ETH's actual published implementation was already in this workspace, unbuilt.**
`src/ocs2_ros2/advance examples/ocs2_perceptive_anymal/` contains
`ocs2_switched_model_interface` (ETH's formulation), `ocs2_anymal_mpc` (the MPC + a
closed-loop dummy node), `segmented_planes_terrain_model` and `ocs2_quadruped_interface`.
Only `convex_plane_decomposition*` (the terrain front-end) had ever been built.

Everything done before this — `ocs2_quadruped_controller`, the barrier weights, the foot
placement/collision/tracking constraints, the lateral hold — patches a **different and
simpler formulation** (`ocs2_legged_robot`), and then tries to make it behave like ETH's.
That is why closing "ETH-parity gaps" one at a time has been such a grind: the gaps are
not parameters, they are a different model.

`colcon build --packages-up-to ocs2_anymal_mpc segmented_planes_terrain_model
ocs2_anymal_commands` → **28 packages, 4.5 minutes, zero errors.** Every external
dependency was already present.

## Porting it to the Go2 was configuration, not code

`getAnymalInterface(urdfString, configFolder)` builds the whole model through pinocchio
from two inputs, so a robot is defined by a config folder of four `.info` files. The
classes are named `Quadruped*`, not `Anymal*` — they were always generic.

`ocs2_anymal_mpc/config/go2/` (new):
- **`frame_declaration.info`** — root link + per-limb (root joint, foot frame, 3 joint
  names) + collision spheres. ETH's limb order LF,RF,LH,RH maps exactly onto the Go2's
  FL,FR,RL,RR, which is the same PIN/MuJoCo order used everywhere else in this project,
  so nothing needed reordering.
- **`task.info`** — from ETH's `c_series` with the Go2 substituted:
  `robotName go2`; **`analyticalInverseKinematics false`** (ANYmal ships an ANALYTIC IK
  model — on a Go2 it would silently solve the wrong leg geometry); joint position limits
  from the URDF (and unlike ANYmal's X-configuration the Go2's four legs are identical, so
  no sign-flipped rear knees); velocity limits 30.1/30.1/20.06; torque limits
  23.7/23.7/35.55; stance height 0.32 m instead of ANYmal's 0.57; Go2 default joint angles.
  ETH's barrier weights, swing settings and cost weights are left exactly as published.
- `multiple_shooting.info`, `targetCommand.info` — unchanged from `c_series`.

`recompileLibraries` must be **true for the first run** (a new robot name needs its own
CppAD libraries generated into `/tmp/ocs2`); it is back to `false` now that
`go2_dynamics_*`, `go2_MotionTrackingCost` and `go2_Precomputation_*` exist there.

## Verified working

```bash
source /opt/ros/jazzy/setup.bash && source ~/ocs2_ws/install/setup.bash
U=$HOME/ocs2_ws/install/go2_description/share/go2_description/urdf/robot.urdf
ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_mpc_node       "$U" go2    # solver
ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_dummy_mrt_node "$U" go2    # closed loop
```

89.4 s of closed-loop simulated time, no errors, log at
`/tmp/ocs2/QuadrupedDummyNodeLog.txt`. Correctness checks on that log:

| check | result |
|---|---|
| steady-state sum of vertical contact forces | **148.11 N** |
| true weight (URDF 15.098 kg x 9.81) | **148.11 N** — error **+0.0%** |
| settled base height | 0.332 m (plausible Go2 stance) |
| joint angles at t=0 | exactly the configured default |
| force distribution | front/rear and left/right symmetric |

The 173.6 N in the first two log rows is the settling transient, not a mass error — worth
noting because it looks like a 17% modelling bug if you read only the head of the file.

## What is still needed (in order)

1. **Gait + velocity command.** It currently stands: `defaultModeSequenceTemplate` is
   STANCE and no target is published. `ocs2_anymal_commands` ships `gait.info` plus gait,
   pose and keyboard command nodes. Expect to retune ETH's ANYmal gait TIMINGS for a
   smaller, faster robot. Small job.
2. **Terrain.** The MPC currently uses the flat `terrainPlane` block. Perceptive operation
   needs `SegmentedPlanesTerrainModelRos` fed by the `convex_plane_decomposition` pipeline
   that ALREADY works in this workspace (elevation map -> planar regions). Moderate job,
   and the perception half is done.
3. **Decide the benchmark level, and be explicit about it in the thesis.** The dummy MRT
   rolls out the MPC's OWN model, so it benchmarks the *planner*, not a plant. That is a
   legitimate and much cheaper comparison, but it is not the same claim as a MuJoCo or
   hardware run. For a plant-level benchmark the MPC's trajectory needs a tracking
   controller — ETH use their own WBC, and this project now has two (the hierarchical
   `WBCQuadruped` and the new contact-constrained QP-WBC), which is itself a defensible
   thesis angle.
4. Only after 1-3: hardware. ETH's stack has never been near this robot.

## What this does NOT change
The existing `ocs2_quadruped_controller` work is not wasted — it is the only path that
currently drives a plant (unitree_mujoco over DDS) and it climbs the cage staircase ~2/6.
Keep it as the deployable baseline while this becomes the formulation-faithful one.

---

## Update 2026-12-01 (later): it WALKS, but gait quality is not yet measured

`drive_eth_go2.py` (new) — ETH ships only KEYBOARD command nodes
(`ModeSequenceKeyboard`, `TargetTrajectoriesKeyboardPublisher`), which cannot be scripted
or swept, so this publishes the two command topics directly and a run becomes repeatable.
Details that took digging:
- the topic namespace is hardcoded `"anymal"` in `QuadrupedMpcNode.cpp` and
  `QuadrupedDummyNode.cpp` regardless of robot, so a Go2 MPC listens there — ETH's own
  command nodes work against it unchanged;
- a gait goes to `anymal_mpc_mode_schedule` as an `ocs2_msgs/ModeSchedule` whose
  `event_times` carries the FULL normalised switching times (n+1) and `mode_sequence` the
  n modes (`createModeSequenceTemplateMsg`);
- mode numbers are a `{LF,RF,LH,RH}` contact bitmask, STANCE=15 — trot is `[9, 6]`;
- target state layout is `[euler(3), position(3), omega(3), v(3), joints(12)]`.

**Result: commanded trot at vx=0.3 makes it walk.** First attempt reached **x = 3.118 m
with lateral y = 0.005 m** (excellent line-holding) before the rollout diverged at
t ~= 53 s. Later runs ran 40-85 s of simulated time with MPC policies flowing and no
divergence at all.

**NOT yet measured: gait quality (speed, stance pattern, tilt).** The trajectory log only
flushes on a clean `QuadrupedLogger` destruction, and in the walking runs the node was
killed before it flushed, so the numbers above come from the divergence exception's state
dump rather than a log. Fix the shutdown path (or add a periodic flush) before quoting any
gait metric.

**Expected next problem:** ETH's gait TIMINGS and `tracking_cost_weights` are tuned for a
~50 kg ANYmal with much longer legs. The one speed estimate available (3.1 m in ~50 s,
~0.06 m/s against a commanded 0.3) suggests the Go2 is taking far too short a stride —
exactly the `stride = commanded velocity x gait period` issue already documented for the
other controller. Retune the gait period and the base-tracking weights for Go2 scale.

### Run recipe
```bash
GAIT=trot VX=0.3 DUR=26 ~/ocs2_ws/run_eth_go2.sh     # detached; logs /tmp/r4_*.log
```
Two traps this cost an hour each:
- **`pkill -f ocs2_anymal_mpc` matches the calling shell's own command line** and kills it
  (exit 144). Use `pkill -x ocs2_anymal_mpc` (matches the executable name, not the cmdline).
- **`unset PYTHONPATH` must come BEFORE sourcing ROS.** After, it strips ROS's own python
  path and the `ros2` CLI dies with "No package metadata was found for ros2cli".
