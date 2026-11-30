# OCS2 perceptive MPC — cage Go2 — state at end of 2026-11-17

## TL;DR

It **climbs the real cage staircase in simulation** (8 cm rise / 15 cm tread): up all three
risers, across the 0.32 m platform, down the far side, then onward. **8 clean full traverses
measured, zero falls, 17-22 m each** (21.9 / 20.5 / 19.9 / 19.1 / 18.8 / 17.0 / 19.3 / 9.8).

It is **not 100% reproducible: ~40% of runs** (4/10 with the final recipe). The pattern,
over 59 logged runs, is exact and worth understanding before you tune anything:

| runs that reached PAST the staircase (n=19) | outcome |
|---|---|
| 8 with lateral drift \|dy\| < 0.10 m | **every one: 0 falls, ran 10-22 m** |
| 11 with \|dy\| > 0.50 m | **every one: fell at the staircase exit** (end-x 2.5-2.8) |

So the CLIMB is solved. What is not solved is holding the centre line, because the MPC
regulates lateral VELOCITY, not position (see item 5), and because this machine's CPU is
parked at 800 MHz so plan quality varies run to run. **Fix the CPU governor before judging
it** (next section). Runs that never reached the stairs at all were compute-starved.

## DO THIS FIRST — the CPU governor

```bash
sudo cpupower frequency-set -g performance
# or: echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
```

MEASURED: cores sit at **800 MHz against a 5000 MHz max** (not thermal — 53 C). The MPC is
an SQP solve over a 1 s horizon inside a 1 kHz loop; at 800 MHz it cannot converge. Every
failure in the final sweeps ran with cpu0 at minimum; both successes ran at 3.0-3.5 GHz.
I could not set this (no passwordless sudo). Identical configs produced end-x 0.45 m and
21.9 m, so a large part of the remaining variance is compute, not control.

## The working recipe

```bash
# task.info  (go2_description/config/ocs2) -- ALREADY APPLIED
swing_trajectory_config { liftOffVelocity 0.2; touchDownVelocity -0.4;
                          swingHeight 0.12; swingTimeScale 0.15 }

# drive: dynamic_walk (NOT trot), with lateral PD
python3 drive_ocs2.py --stand=6 --dur=150 --speed=0.4 --gait=8 \
        --laty=0 --lathold=1.2 --latkd=1.0
```

`clean_ocs2.sh` between every run. `sweep_stairs.sh <label> <scene> <gait> <speed>
<lathold> <dur> <latyaw>` runs one fully automated trial (env: `SWING_H`, `LIFTOFF_V`,
`TOUCHDOWN_V`, `INSET`, `LATKD`) and prints one result line; results accumulate in
`/tmp/sweep_results.txt`, per-run trajectories in `/tmp/track_<label>.txt`.

## What actually made it climb (each measured, in order of impact)

### 1. ETH's barrier weights — the foothold constraint was weighted into irrelevance
`muFootPlacement` was **1e-3** against ETH's published **0.1** (SDF: 1e-4 vs **2.5**).
The constraint was wired and firing, but the optimizer left the convex region for free.
From ETH's own in-tree config: `ocs2_ros2/advance examples/ocs2_perceptive_anymal/
ocs2_anymal_mpc/config/c_series/task.info`. Applied in `PerceptiveLeggedInterface.cpp`.

| | before | after |
|---|---|---|
| footholds OUTSIDE the region | 24.5% | **7%** |
| worst excursion | -340 mm | **-132 mm** |
| FP-GATE first fires | t=44-51 s | **t=10.9 s** |

### 2. GAIT: `dynamic_walk`, not `trot`
`trot` crawls at 0.013 m/s and stalls on the risers. **`dynamic_walk` (command 8) does
0.138 m/s -- 10x -- and traverses.** `command = gait index + 2` (`GaitManager.cpp:54`);
gait.info list order: 0 stance, 1 trot, 2 standing_trot, 3 flying_trot, 4 pace,
5 standing_pace, 6 dynamic_walk, 7 static_walk, ...
**`static_walk` (9) walks BACKWARD** -- its 1.2 s cycle exceeds `mpc.timeHorizon 1.0`, so
the MPC never sees a full cycle. Keep gait cycle < timeHorizon.

### 3. ETH's swing velocities (4x more aggressive than the port's)
`liftOffVelocity 0.05 -> 0.2`, `touchDownVelocity -0.1 -> -0.4`. This alone moved end-x
from **+0.68 m (never reached the stairs)** to **+2.79 m (past the whole staircase)**.

### 4. swingHeight 0.12 -- a sharp optimum, and LOWER is better
| swingHeight | end x | outside | verdict |
|---|---|---|---|
| **0.12** | **+20.5** | 6.2% | clean traverse |
| 0.15 | +2.3 / +2.8 | 7-9% | marginal, falls |
| 0.18 | +0.94 | 27.8% | stalls |
| 0.20 | +0.01 | 25.8% | collapses |

This CONTRADICTS the old repo note ("swingHeight 0.08 -> 0.15, steps clear the risers").
Once the barriers actually bind, a lower swing is better. ETH's anymal value is 0.08.

### 5. Lateral PD -- the reproducibility lever
Across ~15 runs the success predictor was exact: **every traverse had |dy| < 0.05 m,
every failure |dy| > 0.35 m** (drifts off the 1 m staircase). Cause is architectural:
`TargetManager` sets `targetPose(1) = currentPose(1) + cmd*T`, so the MPC regulates
lateral VELOCITY, not POSITION -- disturbances integrate as a random walk. Pure P either
under-corrects or, at kp=2.0, saturates and stalls at the riser. Adding damping
(`--latkd`, world-frame dy/dt, low-passed) fixed it: kd=0.5 -> 0/3, **kd=1.0 -> 2/3**
(19.9 m and 17.0 m at dy = +0.017 / +0.013).

## Tried and REJECTED (do not redo)

- **Foothold hysteresis** (ETH `filterFoothold`, factor 0.333 / deadzone 0.05, ported into
  `ConvexRegionSelector`): **0/4 traversed, all stalled at x~0.5.** My phase-matching by
  stance middle time (+-0.12 s) matches the WRONG phase as the schedule shifts, so the
  deadzone pins the foothold to a stale point and the robot cannot step forward. ETH
  tracks phase identity via `getFootPhaseIfInContact`. Reverted; attempt kept at
  `ConvexRegionSelector.cpp.hyst_attempt` if someone wants to do it properly.
- **Yaw steering** for cross-track error (`--latyaw`): all 3 configs worse or stalled.
- **Longer trot cycle** (switchingTimes 0.3->0.4): fell after 28 s. Gait cycle must stay
  under `mpc.timeHorizon`.
- **swingHeight > 0.15**: see table above.
- **Lateral hold kp=2.0**: holds the line (dy +-0.02) but stalls at the first riser --
  it eats the command authority needed to climb.
- **Foothold inset sweep** (0.00 / 0.02 / 0.04): inconclusive, dominated by run-to-run
  noise. ETH's own `terrainMargin` is **0.0**; the 4 cm inset is kept at the user's
  request (`OCS2_FOOTHOLD_MARGIN`, or `inset:=` on the launch).
- **ETH's MPC rates** (`mpcDesiredFrequency` 100->20 Hz, `mrtDesiredFrequency` 1000->400,
  `useFeedbackPolicy` false->true): **0/4, all stalled at x<0.72 and fell**, even though
  controller overruns dropped to 9-18 (from 26-129). ETH solves at 20 Hz and relies on the
  LQR **feedback policy** between solves; this port's MRT/executor does not apply those
  gains, so the reference is stale for 50 ms and the robot falls. Parity in isolation HURTS
  here -- the surrounding architecture differs. Reverted to the port's 100 Hz design.
- **`sqp.nThreads` 3 -> 4** (ETH's value): **0/4**. Thread contention on a clock-limited
  CPU; every traverse measured tonight used 3. Reverted.
- **Lower commanded speed** (0.3 instead of 0.4): 0/3, stalls before the stairs. The gait
  needs the forward authority.

## Remaining ETH-parity gaps (known, not closed)

- **No foot-position tracking cost.** ETH's anymal formulation has
  `foot_position_x/y/z = 60.0`; `ocs2_legged_robot` (what this port uses) penalises only
  contact forces and foot velocity. Closing this means swapping the model formulation,
  not a parameter.
- **Only the z of the convex-region projection is used.** `positionInWorld.z()` appears
  twice in the perceptive code, `.x()`/`.y()` never -- the horizontal foothold comes from
  the velocity heuristic, and the barrier is what pulls it into the region. (The port DOES
  correctly use `boundaryWithInset.boundary`, matching ETH.)
- `touchdownAfterHorizon`, `errorGain`, `sdfMidswingMargin` (ETH 0.04), `terrainMargin`,
  `previousFoothold*` are all absent from the port's `swing_trajectory_config`.
  `FootCollisionConstraint` uses a hardcoded 0.03 clearance for the whole swing rather
  than ETH's midswing-scaled margin.

## HARDWARE (the reason it would not stand today)

`estimator_type: "ground_truth"` reads the ros2_control `odometer` sensor, which
`HardwareUnitree` fills from **`rt/sportmodestate`**. In LOW-LEVEL control mode -- required
to command motors -- that topic is not published, so `high_states_` stays at its init
`assign(6, 0)`. MEASURED on the robot: `/odom` = `z=0.000 xy=(0.00,0.00) tilt=40.6deg`
constant; the MPC had no base pose and could not stand.

**Fix applied, UNTESTED:** `robot_control_perceptive_hw.yaml` sets
`estimator_type: "from_odom_topic"` -> `FromOdomTopic` (anything not
"ground_truth"/"linear_kalman", `CtrlComponent.cpp:95`) takes the base pose from `/odom`,
fed by OptiTrack. Sim config untouched. Confirm the log says
**"Using Odom Topic Based Estimator"**.

### SAFETY
`HardwareUnitree::write()` publishes a LowCmd **every cycle** from `joint_*_command_` with
**no NaN guard**, and ros2_control initialises command interfaces to NaN. Declining to
spawn a controller does NOT make a run torque-free. **`perception_only:=true` (default) is
the only zero-torque mode** -- it never starts `ros2_control_node`.
E-stop: `/control_input` **command = 1** -> PASSIVE. Or kill the launch.

### Verified on the real robot, zero torque
OptiTrack `/robot_pose` 100 Hz (1.2 ms jitter, 0 gaps) -> tracker->map +90 deg rotation
**exact** (tracker 0.537,1.449 -> map -1.45,+0.54) -> predefined staircase map, elevation
max **0.320 m** -> convex decomposition running. Three bugs fixed en route:
BEST_EFFORT/RELIABLE QoS mismatch (rclpy only WARNS, map silently gets no pose),
`--ros-args -r` remap not applying to `terrain_elevation_pub` (added `--odom-topic=` /
`--odom-besteffort`), and the 90 deg tracker->map frame gap (`odom_to_map.py`, new).

### Tomorrow
```bash
sudo cpupower frequency-set -g performance          # do this first

cd ~/cage_ws && ./run_v7_stairs.sh --observe         # OptiTrack -> /robot_pose, no torque

cd ~/ocs2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash \
  && source ~/cage_ws/install/setup.bash
DISPLAY=:1 ros2 launch ./perceptive_hw.launch.py perception_only:=true mocap_odom:=true
#   verify: /odom in MAP frame = Rz(90deg) x tracker pose; elevation max ~0.320;
#           convex regions appear as you approach the stairs

DISPLAY=:1 ros2 launch ./perceptive_hw.launch.py \
  perception_only:=false observe:=false mocap_odom:=true     # COMMANDS THE ROBOT
/usr/bin/python3 drive_ocs2.py --stand=100000 --dur=45 --speed=0.0   # stand only
/usr/bin/python3 drive_ocs2.py --stand=8 --dur=60 --speed=0.4 --gait=8 \
        --laty=0 --lathold=1.2 --latkd=1.0                   # flat walk, then the stairs
```

Always `clean_ocs2.sh` between runs -- orphaned `convex_plane_decomposition_ros` nodes keep
publishing STALE `planar_terrain` to the live topic (4 racing publishers were found), and
orphaned `mocap_odom_node`s publish `/odom` BEST_EFFORT and silently starve the RELIABLE
subscribers. Both make the robot behave as if blind.

---

# 2026-11-23 — hardware-readiness pass (no robot present; cage powered down)

`./preflight_cage.sh` is new and is now the gate before any torque-enabled cage run. It
checks the five things that have each silently cost a session, and prints the staged
bring-up. All SOFTWARE checks pass; 5 and 6 fail only because the robot/cage are off.

## Defects found and fixed

### 1. The hardware launch pointed at the WRONG-FRAME terrain map  (would have failed silently)
`terrain_elevation_pub.py` ray-casts the scene XML **at the robot's `/odom`
coordinates** (`_sample_scene`, with `offset` assumed `(0,0)`). On hardware `/odom` is
the MAP frame, and in the cage map the real staircase is at **first riser x = 0.00,
centre line y = +0.50** — what `cage_ws/run_stairs.sh`, `dt_mpc_bench/bench_profile.py`
and every successful v7/DT-MPC traverse use.

`perceptive_hw.launch.py` defaulted to `scene_cage_stairs_real.xml`, which is the **sim**
variant: same geometry shifted to x = 1.00, y = 0.00 so the robot (which spawns at the
origin in unitree_mujoco) gets a 1 m run-up. On hardware that places the elevation map
**1 m forward and 0.5 m sideways** of the real steps — the convex decomposition would
have run over empty floor while looking perfectly healthy.

Worth noting *why the earlier zero-torque check did not catch it*: it confirmed
"elevation max 0.320 m, convex decomposition running", i.e. that the map was LIVE. It
never checked that the map was in the right PLACE. The preflight now asserts the scene's
riser/centre coordinates.

**Fixed:** `DEFAULT_SCENE` -> `scene_cage_stairs.xml`, with the frame rule documented at
the definition. Sim launches are unaffected (they pass `scene:=` explicitly).

### 2. `HardwareUnitree::write()` had no NaN guard  (real safety hazard)
It publishes a LowCmd to the motors **every control cycle** from `joint_*_command_`, and
ros2_control initialises command interfaces to **NaN**. So the window between hardware
activation and the first controller update streamed NaN q/kp/kd/tau to the actuators, as
did any mid-run controller fault. Motor behaviour on NaN is undefined.

**Fixed:** a finite-and-in-range check on all 12 joints; on any bad value it publishes a
soft damper (kp=0, kd=2, tau=0) — the same state OCS2 PASSIVE and the deploy scripts use
— and logs once, with a second message when commands become valid again. Publishing
*nothing* would NOT be safe: the motors hold their last command. Ranges: |tau| <= 60,
0 <= kp <= 200, 0 <= kd <= 20. Rebuilt; the preflight verifies the guard is in the
binary.

### 3. `track_ocs2.py` lived only in `/tmp` and was lost to a reboot
Every sweep reported `NO_ODOM` while the controller stack was in fact running
correctly ("MPC thread started", "Switched from passive to OCS2 State"). The run was
fine; only the instrument was gone. **Fixed:** it lives in the workspace, and
`sweep_stairs.sh` copies it to `/tmp` itself and aborts with `NO_TRACKER` if missing.

### 4. Two self-inflicted bugs in the preflight, both worth remembering
- `set -o pipefail` + `grep -q`: `grep -q` exits on first match, the producer dies of
  SIGPIPE, and pipefail converts that into a FAILED check. It reported "NaN guard
  MISSING" on a binary that demonstrably contained the guard. All checks now use
  `grep -c` and compare counts.
- `grep` is line-based, so a single-line regex over the two-line `DEFAULT_SCENE`
  assignment captured the trailing comma instead of the filename.

## Verified healthy
- Estimator: `estimator_type: "from_odom_topic"` reaches `FromOdomTopic`
  (`CtrlComponent.cpp` else-branch) and logs "Using Odom Topic Based Estimator".
- Odom QoS chain is sound: the cage mocap publishes BEST_EFFORT, `odom_to_map.py`
  subscribes BE and republishes **RELIABLE** (`reliable:=true`), which is what
  `FromOdomTopic` (`/odom`, depth 10 = RELIABLE) and `terrain_elevation_pub` need. This
  incompatible-QoS trap has bitten this project twice; the bridge is correct.
- Perception wiring: elevation map published in frame `odom`,
  `convex_plane_decomposition_ros_node` has `target_frame_id: odom` — consistent.
- Build current, `FootTrackingConstraint` compiled in (23 symbols).

## Still open
- **Lateral drift remains the reproducibility limiter**, now confirmed to be independent
  of the CPU governor (see the trial results below). The architectural cause stands:
  `TargetManager` sets `targetPose(1) = currentPose(1) + cmd*T`, so the MPC regulates
  lateral VELOCITY, not position, and disturbances integrate as a random walk. The
  lateral PD (`--latkd`) mitigates but does not solve it. A real fix is a lateral
  POSITION term in the MPC cost, not a knob.
- Hardware has still never been run with torque. Stage it: perception_only -> observe ->
  engage, flat ground first, hoisted.

## Trial results at the `performance` governor (2026-11-23, 4 runs, working recipe)

Scene `scene_cage_stairs_real.xml` (sim frame), gait 8 dynamic_walk, speed 0.4,
swingH 0.12, liftoff 0.2, touchdown -0.4, latkd 1.0, inset 0.04.

| trial | verdict | max z | end x | **y max** | falls | footholds outside |
|---|---|---|---|---|---|---|
| perf1 | BYPASS/DRIFT | 0.578 | +0.355 | **0.545** | 1 | 4.3% |
| perf2 | CLIMBED | 0.722 | +1.049 | 0.323 | 1 | 25.6% |
| perf3 | CLIMBED | 0.684 | +0.641 | 0.147 | 1 | 12.5% |
| perf4 | CLIMBED | 0.723 | **+9.864** | 0.186 | **0** | 9.3% |

**3 of 4 got up onto the 0.32 m platform; 1 of 4 (perf4) was a clean full traverse**
(9.86 m, zero safety triggers). On the powersave governor the recipe gave 4/10. So the
governor does help materially — an earlier note here calling it irrelevant was written
after only 2 trials and was wrong.

**The lateral-drift predictor held exactly, a fourth time:** the one failure had
y max 0.545 (outside the 0.5 m staircase half-width); all three climbs stayed at
0.147-0.323. That is now the single most reliable success/failure discriminator in this
system across ~60 logged runs.

**`footholds outside` does NOT predict success** — perf1 had the *best* value (4.3%) and
failed, perf2 the worst (25.6%) and climbed. Do not tune against it; tune against y max.

---

# 2026-11-30 — the lateral hold was never measured (and never even reachable)

## The headline defect: an unmeasurable knob that silently degraded the working recipe

`OCS2_LATERAL_HOLD` / the in-MPC lateral position hold was written into `TargetManager` on
**2026-11-24 21:39** — AFTER the 11-23 trial table above — defaulting **ON**. Two problems:

1. **`perceptive_mujoco.launch.py` forwarded only `OCS2_FOOT_TRACK_*`.** The env var never
   reached the node, so it could not be turned off, could not be A/B'd, and **no run logged
   before today can be attributed to it either way**. An A/B run in good faith would have
   compared ON against ON and "proved" the hold does nothing. This project has now lost time
   to a launch argument not reaching a node three times.
2. **Defaulting ON silently degraded the one recipe that traverses.** The documented recipe
   runs the external lateral PD (`--lathold=1.2 --latkd=1.0`), which commands a small lateral
   velocity every cycle. The hold reads *any* nonzero lateral command as a deliberate strafe
   and **re-anchors its reference to the already-drifted position** — so it never holds, and
   the two mechanisms fight. Measured: **ymax 1.461**, the worst of every configuration tried.

**Fixed:** all `OCS2_*` vars forwarded; `TargetManager` prints `[TARGET-CFG] lateral_hold=…
rate=… heading_hold=…` at startup; `sweep_stairs.sh` passes the var AND records what the node
actually used in its result line (`lateral_hold=OFF/rate=0.150`); **default is now OFF**, so
the documented recipe behaves as it was measured. Opt in with `OCS2_LATERAL_HOLD=1` *and*
`--lathold=0 --latkd=0`.

## What the hold is actually worth (measured, governor = performance)

Scene `scene_cage_stairs_real.xml`, gait 8, speed 0.4, swingH 0.12, liftoff 0.2, touchdown
-0.4, inset 0.04, dur 150.

| arm | runs | climbed | ymax (the discriminator) |
|---|---|---|---|
| **A: external lateral PD only (hold OFF) — THE DEFAULT** | 6 | **2/6** | **0.268-0.888** |
| C: in-MPC hold alone, unbounded | 3 | 0/3 | 0.517-1.293 |
| D: in-MPC hold alone, rate-limited 0.15 m/s | 3 | 1/3 | 0.296-1.215 |
| both at once (the old silent default) | 1 | 0/1 | **1.461** |

**The unbounded hold is WORSE than the external PD it was meant to replace.** Diagnosis: with
0.5 m of accumulated drift a fixed reference demands 0.5 m of lateral motion inside the 1 s
horizon, which `dynamic_walk` cannot deliver, so the MPC spends authority staggering sideways
instead of climbing. That is the SAME failure already recorded in this file for the external
PD at kp=2.0 ("holds the line but stalls at the first riser — it eats the command authority
needed to climb"), and the reason the external PD works at all is that it **saturates** at
`--latmax=0.35`.

So the hold was given the same bounded authority (`OCS2_LATERAL_RATE`, default 0.15 m/s:
approach the reference at no more than that speed). That lifted it from 0/3 to 1/3 and gave
the single best lateral run of any arm (ymax 0.296), and it reaches higher onto the platform
(maxz 0.753-0.780 vs A's 0.566-0.691) — but it is **not better than A**, and its ymax band is
wide. Left OFF by default on the evidence.

## Honest limits of this comparison
3-6 runs per arm **cannot rank these**: A's own ymax spans 0.268-0.888 across 6 runs with the
identical config. Separating arms whose bands overlap this much needs on the order of 15-20
runs each (~1.5 h per arm at 150 s + setup). The earlier note in this file that "footholds
outside does not predict success — tune against y max" still stands, and y max itself is the
quantity with the widest run-to-run spread.

## Also checked, and already done (no work needed)
The two "remaining ETH-parity gaps" listed above were closed on 2026-11-18, before this
session, and the list was simply stale:
- **Foot-position tracking cost** exists: `FootTrackingConstraint` + `QuadraticPenalty`,
  `OCS2_FOOT_TRACK_MU` default 60, 23 symbols in the binary.
- **x/y of the projection IS used** — `FootTrackingConstraint::target()` returns the full
  `projection.positionInWorld`, matching ETH's `getConvexTerrainAtPositionInWorld`, which
  likewise sets the convex-terrain plane origin to `projection.positionInWorld`.
- Still genuinely absent vs ETH: the **kinematic scoring function**. ETH passes
  `computeKinematicPenalty` (hip position at touchdown AND liftoff, `legOverExtensionPenalty`,
  `nominalLegExtension`) into `getBestPlanarRegionAtPositionInWorld`; the port passes
  `[](const vector3_t&) { return 0.0; }`, so region selection has no preference for a
  kinematically reachable foothold. That is the next real parity item.

## Instrumentation bug worth fixing before trusting foothold numbers
`FP-CLEARANCE min` reports physically impossible values on some runs: **-90420 mm** (D_r1)
and **-27218 mm** (A_r3), i.e. 90 m of foothold error. The mean looks sane (~200-450 mm), so
this is almost certainly the no-region fallback path returning an uninitialised or sentinel
projection rather than a real control event. Do not quote `min` until it is guarded.
