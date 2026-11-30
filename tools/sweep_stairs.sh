#!/usr/bin/env bash
# sweep_stairs.sh — one OCS2 stair run, fully automated, prints one result line.
# Usage: sweep_stairs.sh <label> <scene.xml> <gait_cmd> <speed> <lathold> <dur>
# Env overrides applied to task.info before launch:
#   SWING_H, LIFTOFF_V, TOUCHDOWN_V
set -o pipefail
LABEL="$1"; SCENE="$2"; GAIT="${3:-8}"; SPEED="${4:-0.4}"; LATH="${5:-1.2}"; DUR="${6:-120}"; LATYAW="${7:-0.0}"
WS=$HOME/ocs2_ws
S=$WS/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2
I=$WS/install/go2_description/share/go2_description/config/ocs2

# --- apply task.info knobs -------------------------------------------------
[ -n "$SWING_H" ]     && sed -i "s/^\(  swingHeight  *\)[0-9.]*/\1$SWING_H/"        "$S/task.info"
[ -n "$LIFTOFF_V" ]   && sed -i "s/^\(  liftOffVelocity  *\)[0-9.-]*/\1$LIFTOFF_V/" "$S/task.info"
[ -n "$TOUCHDOWN_V" ] && sed -i "s/^\(  touchDownVelocity  *\)[0-9.-]*/\1$TOUCHDOWN_V/" "$S/task.info"
# FEEDBACK POLICY (2026-11-24). ETH solves at 20 Hz and relies on the LQR feedback
# policy between solves; this port left useFeedbackPolicy=false. StateOCS2 already calls
# evaluatePolicy(), which for a LinearController computes u_ff + K*(x - x_nom), so the
# gains may flow through the EXISTING call. This was previously tested ONLY bundled with
# mpcDesiredFrequency 100->20 and mrt 1000->400 (result 0/4), so the blame on the
# feedback policy was confounded -- the 20 Hz solve rate is the likelier culprit.
# FEEDBACK=true tests it ALONE at the port's native 100 Hz.
[ -n "$FEEDBACK" ] && sed -i "s/^\(  useFeedbackPolicy  *\)[a-z]*/\1$FEEDBACK/" "$S/task.info"
cp "$S/task.info" "$I/task.info"

# track_ocs2.py used to live only in /tmp and vanished on reboot, which made every
# sweep report NO_ODOM while the controller was actually running fine. Install it here
# so the harness cannot be silently de-instrumented again.
cp -f "$WS/track_ocs2.py" /tmp/track_ocs2.py 2>/dev/null || {
  echo "$LABEL NO_TRACKER (missing $WS/track_ocs2.py)"; exit 1; }

"$WS/clean_ocs2.sh" >/dev/null 2>&1
cd $HOME/unitree_mujoco/simulate/build || exit 1
DISPLAY=:1 taskset -c 20-23 ./unitree_mujoco -r go2 -s "$(basename "$SCENE")" >/tmp/sw_plant.log 2>&1 &
sleep 6
cd "$WS" || exit 1
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source install/setup.bash >/dev/null 2>&1
OCS2_FOOT_TRACK_MU="${OCS2_FOOT_TRACK_MU:-60}" \
OCS2_LATERAL_HOLD="${OCS2_LATERAL_HOLD:-0}" \
 OCS2_LATERAL_RATE="${OCS2_LATERAL_RATE:-0.15}" \
DISPLAY=:1 nohup ros2 launch ./perceptive_mujoco.launch.py scene:="$SCENE" rviz:=false inset:="${INSET:-0.04}" \
  >/tmp/sw_ctrl.log 2>&1 &
# wait for the MPC thread instead of a fixed sleep
for i in $(seq 1 40); do grep -q "MPC thread started" /tmp/sw_ctrl.log && break; sleep 1; done
grep -q "MPC thread started" /tmp/sw_ctrl.log || { echo "$LABEL LAUNCH_FAILED"; exit 1; }
sleep 3
nohup /usr/bin/python3 drive_ocs2.py --stand=6 --dur="$DUR" --speed="$SPEED" --gait="$GAIT" \
  --laty=0 --lathold="$LATH" --latmax=0.35 --latyaw="$LATYAW" --latkd="${LATKD:-0.0}" >/tmp/sw_drive.log 2>&1 &
sleep 7
TRACK=$(timeout $((DUR+20)) /usr/bin/python3 /tmp/track_ocs2.py $((DUR-10)) 2>/dev/null)
echo "$TRACK" > "/tmp/track_$LABEL.txt"
grep -n "Safety check failed" /tmp/sw_ctrl.log > "/tmp/falls_$LABEL.txt" 2>/dev/null
FALLS=$(grep -c "Safety check failed" /tmp/sw_ctrl.log 2>/dev/null)
# MPC starvation: on the powersave governor cores sit at 800 MHz (max 5000) and the
# SQP cannot converge in the 1 kHz loop. Overruns are the direct measure of that.
OVR=$(grep -c "Overrun detected" /tmp/sw_ctrl.log 2>/dev/null)
FREQ=$(( $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo 0) / 1000 ))
CLEAR=$(grep "FP-CLEARANCE" /tmp/sw_ctrl.log 2>/dev/null | tail -1 | sed 's/.*mean=/mean=/')
# Record what the node ACTUALLY used, not what we think we passed.
LATCFG=$(grep -oE "lateral_hold=(ON|OFF) rate=[0-9.]+" /tmp/sw_ctrl.log 2>/dev/null | tail -1 | tr " " "/")
[ -z "$LATCFG" ] && LATCFG="lateral_hold=UNKNOWN"
MAXZ=$(echo "$TRACK" | grep -oE "MAX z = [0-9.]+" | grep -oE "[0-9.]+$")
ENDX=$(echo "$TRACK" | grep -oE "^END *x=[+-][0-9.]+" | grep -oE "[+-][0-9.]+")
DX=$(echo "$TRACK" | grep -oE "dx=[+-][0-9.]+" | head -1 | cut -d= -f2)
DY=$(echo "$TRACK" | grep -oE "dy=[+-][0-9.]+" | head -1 | cut -d= -f2)
[ -z "$MAXZ" ] && MAXZ="NO_ODOM"
# CLIMB verdict. end-x alone is NOT sufficient: a run can satisfy it by walking AROUND
# the 1 m-wide staircase (measured 2026-11-18: trot reached x=13.5 m with y peaking at
# +1.112, i.e. outside the +-0.50 footprint, and maxz only 0.535). A real climb needs the
# base up on the 0.32 m platform (~0.66+) AND y inside the footprint for the whole run.
YMAX=$(echo "$TRACK" | grep -oE "y range \[[^]]*\]" | grep -oE "[+-][0-9.]+" | awk '{v=($1<0?-$1:$1); if(v>m)m=v} END{printf "%.3f", m}')
CLIMB=$(awk -v m="$MAXZ" -v y="$YMAX" 'BEGIN{ if (m=="NO_ODOM"||m=="") {print "NO_DATA"} else if (m+0>0.66 && y+0<0.50) {print "CLIMBED"} else if (y+0>=0.50) {print "BYPASS/DRIFT"} else {print "no-climb"} }')
printf "RESULT %-18s %-13s maxz=%-6s endx=%-8s ymax=%-6s falls=%-3s %-18s %s\n" \
  "$LABEL" "$CLIMB" "$MAXZ" "$ENDX" "$YMAX" "$FALLS" "$LATCFG" "$CLEAR"
"$WS/clean_ocs2.sh" >/dev/null 2>&1
