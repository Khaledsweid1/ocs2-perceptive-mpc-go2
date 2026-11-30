#!/usr/bin/env bash
# preflight_cage.sh — everything that must be true BEFORE the OCS2 perceptive MPC is
# allowed to put torque into the real Go2 in the drone cage.
#
#   ./preflight_cage.sh            # run every check, touch nothing  (default)
#   ./preflight_cage.sh --perception   # checks, then launch perception_only (ZERO torque)
#
# This script NEVER engages a controller. Engaging is a separate, deliberate command
# printed at the end.
#
# WHY A PREFLIGHT AT ALL: the failure modes that cost whole cage sessions on this robot
# were all silent -- an incompatible-QoS subscription that simply receives nothing, a
# terrain map authored in the wrong frame, a CPU parked at 800 MHz so the SQP cannot
# converge, and an estimator reading a topic that low-level mode does not publish. None
# of them announce themselves; each one has a check below.
# NO `set -o pipefail` here. Every check below is of the form `producer | grep -q X`;
# grep -q exits on the FIRST match, the producer then dies of SIGPIPE, and pipefail
# turns that success into a failed check. It cost a false "NaN guard MISSING" on a
# binary that demonstrably contained the guard. Where a pipeline's exit status matters,
# use `grep -c` (which consumes all input) and compare the count.
WS="$HOME/ocs2_ws"
FAIL=0
ok()   { printf '  \033[32mOK\033[0m   %s\n' "$1"; }
bad()  { printf '  \033[31mFAIL\033[0m %s\n' "$1"; FAIL=1; }
warn() { printf '  \033[33mWARN\033[0m %s\n' "$1"; }
hdr()  { printf '\n=== %s ===\n' "$1"; }

# ── 1. CPU governor ─────────────────────────────────────────────────────────
# MEASURED: on powersave these cores sit at 800 MHz against a 5000 MHz max (not
# thermal). The MPC is an SQP over a 1 s horizon inside a 1 kHz loop; at 800 MHz it
# cannot converge, and identical configs produced end-x 0.45 m and 21.9 m. Reproducibility
# was ~40% on powersave. This is the single biggest lever on this machine.
hdr "1. CPU governor"
GOV=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)
NGOV=$(for c in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do cat "$c"; done \
        2>/dev/null | sort -u | wc -l)
if [ "$GOV" = performance ] && [ "$NGOV" = 1 ]; then
  ok "all cores on 'performance'"
else
  bad "governor is '$GOV' (want performance on all cores)"
  echo "       fix:  sudo cpupower frequency-set -g performance"
fi

# ── 2. build state ──────────────────────────────────────────────────────────
hdr "2. workspace build"
[ -d "$WS/install" ] && ok "install/ present ($(ls "$WS/install" | wc -l) packages)" \
                     || bad "no install/ -- colcon build first"
CTRL_LIB=$(find "$WS/install" -name 'libocs2_quadruped_controller*' 2>/dev/null | head -1)
if [ -n "$CTRL_LIB" ]; then
  NEWEST=$(find "$WS/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller" \
            \( -name '*.cpp' -o -name '*.h' \) 2>/dev/null | xargs ls -t 2>/dev/null | head -1)
  if [ -n "$NEWEST" ] && [ "$NEWEST" -nt "$CTRL_LIB" ]; then
    bad "controller sources newer than the build -- rebuild (stale colcon has bitten this repo before)"
  else
    ok "controller build is current"
  fi
else
  bad "ocs2_quadruped_controller not built"
fi
HW_LIB=$(find "$WS/install/hardware_unitree_sdk2" -name '*.so' 2>/dev/null | head -1)
if [ -n "$HW_LIB" ] && \
   [ "$(strings "$HW_LIB" 2>/dev/null | grep -c 'sending DAMPING')" -gt 0 ]; then
  ok "NaN/range command guard compiled into hardware_unitree_sdk2"
else
  bad "hardware NaN guard MISSING -- write() would stream NaN to the motors"
fi

# ── 3. estimator config ─────────────────────────────────────────────────────
# estimator_type: ground_truth reads the ros2_control `odometer` sensor, which
# HardwareUnitree fills from rt/sportmodestate. In LOW-LEVEL mode -- required to command
# motors -- that topic is NOT published, so the pose stays at its init assign(6,0).
# MEASURED on the robot: /odom = z=0.000 xy=(0,0) tilt=40.6deg constant; the MPC had no
# base pose and could not stand.
hdr "3. estimator (must not be ground_truth on hardware)"
EST=$(grep -oP 'estimator_type:\s*"\K[^"]+' "$WS/robot_control_perceptive_hw.yaml" 2>/dev/null | head -1)
case "$EST" in
  from_odom_topic) ok "estimator_type = from_odom_topic (FromOdomTopic, reads /odom)" ;;
  ground_truth)    bad "estimator_type = ground_truth -- will read an unpublished topic in low-level mode" ;;
  "")              bad "could not read estimator_type from robot_control_perceptive_hw.yaml" ;;
  *)               warn "estimator_type = $EST (anything not ground_truth/linear_kalman -> FromOdomTopic)" ;;
esac

# ── 4. terrain map frame ────────────────────────────────────────────────────
# terrain_elevation_pub.py ray-casts the scene XML at the robot's /odom coordinates
# (it assumes odom == world). On hardware /odom is the MAP frame, and the real cage
# staircase is at first riser x=0.00, centre line y=+0.50. A scene authored anywhere
# else decomposes convex regions over empty floor -- and the zero-torque check that
# reported "elevation max 0.320" confirmed the map was LIVE, not that it was in the
# right PLACE.
hdr "4. terrain scene frame"
# DEFAULT_SCENE spans two source lines, and grep is line-based -- a single-line regex
# matched the trailing comma instead of the filename. Pull the .xml basename out of the
# DEFAULT_SCENE statement with python so the assignment can wrap however it likes.
SCENE=$(/usr/bin/python3 - "$WS/perceptive_hw.launch.py" <<'PYEOF'
import re, sys
src = open(sys.argv[1]).read()
m = re.search(r'^DEFAULT_SCENE\s*=\s*(.*?\))\s*$', src, re.M | re.S)
print(re.findall(r'"([^"]*\.xml)"', m.group(1))[-1] if m else "")
PYEOF
)
SCENE_PATH="$HOME/unitree_mujoco/unitree_robots/go2/$SCENE"
if [ -f "$SCENE_PATH" ]; then
  RISER=$(grep -oP 'name="up1"[^>]*pos="\K[^"]+' "$SCENE_PATH" | awk '{print $1}')
  CENTRE=$(grep -oP 'name="up1"[^>]*pos="\K[^"]+' "$SCENE_PATH" | awk '{print $2}')
  HALF=$(grep -oP 'name="up1"[^>]*size="\K[^"]+' "$SCENE_PATH" | awk '{print $1}')
  FIRST=$(awk -v p="$RISER" -v h="$HALF" 'BEGIN{printf "%.3f", p-h}')
  echo "       scene: $SCENE   first riser x=$FIRST   centre y=$CENTRE"
  INx=$(awk -v v="$FIRST" 'BEGIN{print (v>-0.05 && v<0.05)?1:0}')
  INy=$(awk -v v="$CENTRE" 'BEGIN{print (v>0.40 && v<0.60)?1:0}')
  if [ "$INx" = 1 ] && [ "$INy" = 1 ]; then
    ok "scene is in the MAP frame (riser x~0.00, centre y~+0.50)"
  else
    bad "scene is NOT in the cage map frame -- elevation map will be offset from the real steps"
    echo "       want riser x~0.00 and centre y~+0.50; use scene_cage_stairs.xml"
  fi
else
  bad "scene file not found: $SCENE_PATH"
fi

# ── 5. network + robot ──────────────────────────────────────────────────────
hdr "5. robot link"
IFACE=${IFACE:-eno1}
if [ "$(ip link show "$IFACE" 2>/dev/null | grep -c 'state UP')" -gt 0 ]; then
  ok "$IFACE is UP"
else
  bad "$IFACE is not UP (cage NIC). A reboot has been needed for this before."
fi
if ping -c2 -W1 192.168.123.161 >/dev/null 2>&1; then
  ok "robot pings (192.168.123.161)"
else
  bad "robot does not ping -- is it powered and cabled?"
fi
# multicast route: without it the robot's DDS reads 0 Hz even though it pings
if [ "$(ip route show | grep -c '224.0.0.0/4')" -gt 0 ]; then
  ok "multicast route present"
else
  warn "no 224.0.0.0/4 route -- robot DDS may read 0 Hz; fix: sudo ip route add 224.0.0.0/4 dev $IFACE"
fi

# ── 6. OptiTrack pose ───────────────────────────────────────────────────────
hdr "6. OptiTrack -> /robot_pose (start cage_ws first)"
if ( set +u; source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
     source "$HOME/cage_ws/install/setup.bash" >/dev/null 2>&1
     [ "$(timeout 10 ros2 topic hz /robot_pose --window 10 2>/dev/null \
            | grep -c 'average rate')" -gt 0 ] ); then
  ok "/robot_pose publishing"
  ( set +u; source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
    source "$HOME/cage_ws/install/setup.bash" >/dev/null 2>&1
    timeout 12 /usr/bin/python3 "$HOME/dt_mpc_bench/place_robot.py" 2>/dev/null \
      | grep -m1 'at map' | sed 's/^/       /' )
else
  bad "/robot_pose silent -- run:  cd ~/cage_ws && ./run_v7_stairs.sh --observe"
fi

hdr "RESULT"
if [ "$FAIL" = 0 ]; then
  printf '  \033[32mALL CHECKS PASSED\033[0m\n\n'
else
  printf '  \033[31mFIX THE FAILURES ABOVE BEFORE ENERGISING THE ROBOT\033[0m\n\n'
fi

cat <<'TXT'
Staged bring-up — do these IN ORDER, confirming each before the next:

  # stage 1: perception only. ZERO TORQUE. ros2_control_node is never started, so the
  # robot cannot be addressed. Verify in RViz that the convex regions land on the REAL
  # staircase, and that /odom in the map frame matches the tracker pose rotated +90 deg.
  cd ~/ocs2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash \
    && source ~/cage_ws/install/setup.bash
  DISPLAY=:1 ros2 launch ./perceptive_hw.launch.py perception_only:=true mocap_odom:=true
  #   want: "Using Odom Topic Based Estimator", elevation max ~0.320,
  #         convex regions on the steps as you carry the robot toward them

  # stage 2: controller manager + broadcasters, no MPC.  NOT torque-free.
  DISPLAY=:1 ros2 launch ./perceptive_hw.launch.py perception_only:=false observe:=true

  # stage 3: engage the MPC. Hoisted, e-stop in hand.
  DISPLAY=:1 ros2 launch ./perceptive_hw.launch.py perception_only:=false observe:=false

  # drive (the recipe that traversed in sim):
  python3 drive_ocs2.py --stand=6 --dur=150 --speed=0.4 --gait=8 \
          --laty=0 --lathold=1.2 --latkd=1.0

E-STOP:  publish /control_input command = 1  -> PASSIVE.  Or kill the launch.
CLEANUP: ./clean_ocs2.sh  between every run (never `pkill -f`, it self-matches).
TXT
exit $FAIL
