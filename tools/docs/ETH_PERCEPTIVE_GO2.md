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

---

## Update 2026-12-01 (final): IT RUNS ON UNEVEN TERRAIN

### Correction to the previous update
The earlier "~0.06 m/s, stride far too short, ETH's ANYmal gait timings need a Go2 retune"
conclusion was **WRONG**. It came from a run corrupted by **4 orphaned MPC nodes** left over
from killed attempts, all publishing to the same hardcoded `anymal_*` topics — racing
policies that diverge the rollout almost immediately. Clean up orphans and the MPC tracks
the commanded velocity essentially exactly. **No gait retune is needed.** This is the same
hazard `clean_ocs2.sh` exists for, and it cost a wrong conclusion in a written report.

(The self-inflicted part: `pkill -f ocs2_anymal_mpc` matches the calling shell's OWN command
line and kills it, so the cleanup I thought was running never ran. Use `pkill -x`.)

### Flat ground
| commanded | achieved | distance | stance | roll/pitch max |
|---|---|---|---|---|
| 0.30 m/s | **0.303** | 8.24 m | 2.00 (clean trot) | 0.2 / 0.6 deg |
| 0.60 m/s | **0.570** | 15.39 m | 2.00 | 0.5 / 0.8 deg |

Base height holds 0.325-0.328 m with a 0.004-0.005 m standard deviation. Modes 6 and 9 at
exactly 50/50 is a textbook trot.

### Uneven terrain — `scene_rough_varied.xml` (the project's 8-zone rough course)
**10.263 m, upright for the whole 43.9 s, ZERO divergence.** Speed 0.283 against a
commanded 0.300 (94%); clean trot throughout; base z 0.326 +- 0.011 m; roll/pitch max
4.0 / 3.6 deg; lateral drift 0.767 m (vs 0.129 m on flat — terrain pushes it around). The
run ended because the drive duration expired, not because it fell.

### The perceptive chain, verified link by link with `ros2 topic hz`
| topic | rate |
|---|---|
| `/odom` (from `eth_obs_to_odom.py`) | 20.0 Hz |
| `/elevation_mapping/elevation_map_raw` | 5.0 Hz |
| **`/convex_plane_decomposition_ros/planar_terrain`** | 5.0-6.3 Hz |

That last topic is exactly what ETH's `TerrainReceiverSynchronizedModule` subscribes to, and
that module is **already wired into `QuadrupedMpcNode`** — so terrain needed no code at all,
only the existing `convex_plane_decomposition` pipeline plus one bridge
(`eth_obs_to_odom.py`, new) to republish the MPC's observation as `/odom` so the ray-cast
elevation map follows the robot. Verify the rates before trusting any terrain result; the
pipeline looks healthy when it is publishing nothing.

### Still open
1. **The discrete cage staircase defeats it.** On `scene_cage_stairs_real.xml` it walks to
   the first riser (x=1.5 of a staircase starting at 1.0) and the rollout diverges
   (`IntegratorBase: maximum number of function calls`). Rough, continuous terrain is fine;
   an 8 cm step is not. First things to try: `swingHeight` 0.08 -> 0.12 (the value the other
   controller needed for these exact stairs) and the ODE45 `maxNumStepsPerSecond`, since the
   failure is an integrator blow-up at a contact discontinuity rather than a fall.
2. **Lateral drift grows on terrain** (0.129 -> 0.767 m). Same architectural story as the
   other controller, and ETH's own `Base2dReferenceTrajectory` integrates position from a
   FIXED start rather than re-anchoring to the current pose, so the fix here is to publish
   a proper position reference instead of my per-cycle `current + v*T` target.
3. **Plant level.** This is still the dummy MRT, i.e. the MPC rolled out against its OWN
   model. Good enough to benchmark the PLANNER on uneven terrain; not the same claim as a
   MuJoCo or hardware run.

### Run recipe
```bash
SCENE=$HOME/unitree_mujoco/unitree_robots/go2/scene_rough_varied.xml \
  ~/ocs2_ws/run_eth_terrain.sh          # terrain + MPC + dummy + driver, detached
VX=0.6 ~/ocs2_ws/run_eth_go2.sh         # flat, no terrain pipeline
```

---

## Update 2026-12-01 (stairs): three fixes, climbs one riser, not yet the staircase

Each change measured separately on `scene_cage_stairs_real.xml` (risers at x = 1.00, 1.15,
1.30, 1.45; 0.08 m rise, 0.15 m tread; platform top ~0.64 m base height).

| | reached x | lateral max | climbed to | outcome |
|---|---|---|---|---|
| baseline (swingH 0.08) | 1.518 | 0.111 | z 0.32 (nothing) | diverges at riser 1 |
| **+ swingHeight 0.12** | 1.911 | 0.076 | z 0.353 | diverges, but climbing |
| + integrator headroom | 1.812 | 0.063 | z 0.384 | **no effect — see below** |
| **+ muJointsPosition 5.0** | 9.382 | **4.225** | z 0.428 | no divergence, but walked AROUND |
| **+ latched reference** | 1.712 | **0.115** | **z 0.395** | climbs riser 1, diverges at riser 2 |

### 1. `swingHeight` 0.08 -> 0.12 — helped
ETH's 0.08 is ANYmal's value; 0.12 is what the other controller needed on these exact
stairs. Reach went 1.518 -> 1.911 m and the base started gaining height.

### 2. The integrator was NOT the problem — ruled out
The failure presents as `[IntegratorBase] Integration terminated since the maximum number of
function calls is reached`, which reads like a step-budget shortage. It is not.
`maxNumStepsPerSecond` 10000 -> 200000 and tolerances loosened 10x (verified applied in the
node's own startup print) changed nothing. The recorded states immediately before the
failure are healthy — base z 0.33-0.38, vx 0.3-0.5, roll/pitch < 4 deg, |omega| < 1 — so the
blow-up happens inside one rollout step. **Raising an integrator limit cannot fix a genuine
divergence**; read the error as a symptom, not a cause.

### 3. The real cause was JOINT LIMITS, and it is Go2-specific
The trajectory showed the MPC driving joints past their mechanical stops: calf to **-2.847**
against a -2.723 bound, thigh to **3.549** against 3.491 — 46 violating samples. Past a stop
the leg kinematics go singular and the rollout runs away.

Why it is Go2-specific: **the Go2 knee range is 1.885 rad with an upper bound of -0.838**,
i.e. it can never straighten past -48 deg. ANYmal's KFE has 2.70 rad and reaches 0. ETH's
barrier weight `muJointsPosition 0.1` is tuned for that much roomier joint and does not hold
the Go2's. **0.1 -> 5.0 (delta 0.01 -> 0.05): violations 46 -> 0, divergence gone, full 45 s
run.** This is the single most important Go2 adaptation found so far.

### 4. My own driver was the drift
With the divergence fixed, the failure changed character: **4.225 m of lateral drift** — it
walked around the staircase rather than up it (max base z 0.428, never on the platform).
Cause was mine: the driver set the target to `current pose + v*T` every cycle, re-anchoring
the reference to wherever the robot had drifted, so lateral error was never penalised. ETH
does not do this — `generate2DExtrapolatedBaseReference` integrates from a FIXED
`initialState`. Latching the origin and heading at gait start: **lateral 4.225 -> 0.115 m**,
holding the centre line to +-0.03 m on the steps. (Exactly the same mistake, and the same
fix, as the `TargetManager` issue in the other controller.)

### Where it stands
It now **climbs the first riser** — base z 0.326 at x=1.0 -> 0.395 at x=1.4, about one full
8 cm step — holds the line, and then diverges at the second riser. One residual joint
violation survives (RR_calf **over-straightening** to -0.507 against its -0.838 stop), which
is the leg reaching too far DOWN or FORWARD rather than folding.

**Next lever, and it is the same class of problem as #3:** ETH's swing planner carries
`nominalLegExtension` and `legOverExtensionPenalty` scaled for ANYmal. The Go2's leg is
0.426 m fully extended (0.213 thigh + 0.213 calf) against ANYmal's much longer one, so those
defaults over-reach. They are not in the Go2 config yet, so they are at ETH's defaults.
Set them for Go2 geometry before anything else.

Rough terrain remains unaffected and clean: 10.26 m, zero divergence (above).

---

## Update 2026-12-01 (leg extension + swing height): rough terrain improved, staircase still unsolved

### The leg-extension finding was real but the fix was NEUTRAL
`nominalLegExtension` and `legOverExtensionPenalty` were absent from the config, so they sat
at the code defaults in `SwingTrajectoryPlanner.h`: **0.55 m** and 5.0. 0.55 m is ANYmal's,
and **the Go2's leg is only 0.426 m fully extended** (0.213 thigh + 0.213 calf) — so the
over-extension guard was set BEYOND the robot's physical maximum and could never activate.
That looked like a clean explanation for RR_calf over-straightening.

Setting 0.38 m (89% of full extension) and raising the penalty to 10.0 **changed nothing**:
reach 1.712 -> 1.613 m, max base z 0.395 -> 0.383, same divergence. Verified applied in the
node's startup print. So the inert guard was real, but it was not the binding mechanism —
**a correct diagnosis of a latent bug is not the same as finding the cause.**

### swingHeight 0.12 -> 0.20 got furthest, but turns a quiet death into a tip
Swing height is measured from the LIFTOFF plane, so stepping up an 8 cm riser with 0.12
leaves only 4 cm over the upper tread edge. 0.20 gave the furthest reach yet (**x=1.992**,
base z +0.07) but it then **tipped** — roll 54.6 deg, pitch 27.3 deg — rather than dying
quietly in the integrator.

### Net on the cage staircase, after four targeted fixes
| fix | effect |
|---|---|
| swingHeight 0.08 -> 0.12 -> 0.20 | helped reach: 1.518 -> 1.911 -> 1.992 m |
| **muJointsPosition 0.1 -> 5.0** | **decisive for the divergence** (violations 46 -> 0) |
| **latched reference** | **decisive for drift** (4.225 -> 0.115 m) |
| integrator headroom | neutral — ruled the integrator out |
| nominalLegExtension 0.55 -> 0.38 | neutral |

It climbs roughly one 8 cm riser (base z 0.326 -> 0.394) holding the centre line to ~0.05 m,
then tips or diverges. **Not solved.**

### Why this may be closer to a capability limit than a tuning gap
**8 cm is 25% of the Go2's 0.32 m standing height.** The same proportion on ANYmal (0.57 m
standing) would be a **14 cm** step. ETH's published perceptive-MPC parameters, gait timings
and swing settings are all tuned at the ANYmal proportion, so the cage staircase asks this
formulation for a proportionally much larger step than it was designed around. Four
independent, well-motivated parameter fixes each moved the reach and none summited. Before
spending more on tuning, test the proportion directly: run a staircase with **4-5 cm**
risers (`scene_rough_varied` already contains 5 cm steps and it crosses those fine over
10 m). If 5 cm summits and 8 cm never does, the honest conclusion is a scale limit, and the
thesis statement is about terrain difficulty rather than a missing parameter.

### ROUGH TERRAIN: no regression — strictly BETTER with the stairs-tuned config
| | before | after |
|---|---|---|
| distance | 10.263 m | **11.215 m** |
| speed (cmd 0.300) | 0.283 | **0.302** |
| lateral drift | 0.767 m | **0.066 m** (12x) |
| roll/pitch max | 4.0 / 3.6 deg | 3.7 / 2.9 deg |
| divergence | none | none |

The latched reference fixed drift on rough terrain too, which was not the reason it was
added. **This config is the one to use** — it is better than the original on the terrain
that works, and no worse on the staircase that does not.

---

## Update 2026-12-01 (the 5 cm test): THE 8 cm STAIRCASE IS SOLVED — and the bug was mine

### What the 5 cm test actually revealed
The 5 cm staircase traversed on the first try (11.4 m, upright 45.5 s, zero divergence), so
the obvious reading was "confirmed: 8 cm is a scale limit". It was not. The clearance profile
gave it away — base height ABOVE the terrain collapsed as it climbed:

| x | terrain | base z | clearance |
|---|---|---|---|
| 1.00 | 0.00 | 0.316 | **0.316** |
| 1.38 | 0.15 | 0.350 | 0.200 |
| 1.70 | 0.20 | 0.370 | **0.170** |
| 2.60 | 0.00 | 0.321 | 0.321 |

The robot was crouching by exactly the terrain height, because **my driver commanded an
ABSOLUTE world base height** (`v[5] = 0.32`). ETH does not: their command path applies
`adaptDesiredPositionHeightToTerrain`, offsetting the desired height by the terrain under
the robot. On the 8 cm staircase, whose platform is 0.32 m, that bug demands the base sit
**AT the platform surface** — a physically impossible target. That, not any capability
limit, is what tipped and diverged it.

### The fix, and the result
`TerrainProbe` in the driver ray-casts the same scene the elevation publisher samples and
commands stance height **above the local terrain** (`--scene=`). On the 8 cm cage staircase:

| x | terrain | base z | clearance |
|---|---|---|---|
| 1.00 | 0.00 | 0.370 | 0.370 |
| 1.23 | 0.16 | 0.395 | 0.235 |
| **1.70** | **0.32** | **0.599** | **0.279** |
| 2.33 | 0.08 | 0.469 | 0.389 |
| 2.60 | 0.00 | 0.372 | 0.372 |

**Max base z 0.632 against a summit of ~0.64 — it goes up all four 8 cm risers, across the
platform, down the far side, and keeps walking to 11.4 m, upright for 45 s with no
divergence. Reproduced twice (0.632 and 0.632, platform clearance 0.279 and 0.281).**
Clean trot throughout. Cost: roll/pitch reach 21.6/29.7 deg on the steps (2 deg on flat) and
lateral drift 0.18-0.21 m, both well inside the 0.5 m staircase half-width.

### Retract the scale-limit conclusion
The previous entry argued this was "closer to a capability limit than a tuning gap" because
8 cm is 25% of the Go2's standing height. **That was wrong.** Four parameter fixes had each
moved the reach without summiting, which looked like an asymptote; in fact a single bug in my
own command path was making the target impossible, and the ceiling moved the moment it was
removed. Lesson: *diminishing returns from tuning is not evidence of a capability limit* —
it can equally mean the thing being tuned is not the thing that is wrong.

The 5 cm test was still worth running: it was the measurement that exposed the real bug, just
not in the way it was designed to.

### NOT yet verified
The rough-terrain regression with the height fix. The run was lost to a harness timing issue
(the driver's `TerrainProbe` spends most of its startup loading the large `scene_rough_varied`
XML into mujoco, so the MRT's window expired first). Rough terrain measured 11.2 m clean with
the latched reference BEFORE this change; re-run it with a longer MRT window, or load the
probe lazily, before quoting rough numbers for this config.

### Harness traps that cost real time today
- **`pkill -f <pattern>` matches the calling shell's OWN command line** and kills it when the
  pattern appears in the command being run. It bit three separate times, silently eating runs
  that appeared to launch. Use `pkill -x`, or do the cleanup inside a script file.
- **Overlapping driver processes corrupt the CSV with NUL bytes** — two writers at
  independent file offsets. Looks like file corruption; is really a missing predecessor kill.
