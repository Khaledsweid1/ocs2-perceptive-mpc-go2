#!/usr/bin/env bash
# Kill the ENTIRE OCS2 perceptive stack. Orphaned convex_plane_decomposition_ros
# nodes keep publishing STALE planar_terrain to the same topic as the live one,
# so the controller sees terrain from a dead run and behaves as if blind.
# Verified 2026-11-17: 4 convex publishers were live on one topic.
# NOTE: match on /proc/PID/comm, never `pkill -f` (it self-matches this script).
set -o pipefail
# mocap_odom_node / natnet_ros2_nod are ROS entry-point scripts, so their comm is the
# SCRIPT name, not python3 -- the old python3-cmdline match missed them and four stale
# mocap_odom_node instances then published /odom BEST_EFFORT, starving the RELIABLE
# subscribers (drive_ocs2 lateral hold, the tracker) with only a QoS warning.
PATTERNS='^ros2_control|^robot_state_pu|^rviz2|^convex_plane_de|^unitree_mujoco|^spawner|^mocap_odom|^natnet|^odom_to_map'
PIDS=$(ps -eo pid,comm --no-headers | awk -v p="$PATTERNS" '$2 ~ p {print $1}')
# python helper nodes, matched by script name (not by the bare interpreter)
for q in $(pgrep -x python3 2>/dev/null); do
  c=$(tr '\0' ' ' < /proc/$q/cmdline 2>/dev/null)
  case "$c" in
    *terrain_elevation_pub*|*viz_helper*|*drive_ocs2*|*track_ocs2*) PIDS="$PIDS $q";;
  esac
done
[ -n "${PIDS// /}" ] && kill -9 $PIDS 2>/dev/null
sleep 2
LEFT=$(ps -eo pid,comm --no-headers | awk -v p="$PATTERNS" '$2 ~ p {print $1}')
for q in $(pgrep -x python3 2>/dev/null); do
  c=$(tr '\0' ' ' < /proc/$q/cmdline 2>/dev/null)
  case "$c" in *terrain_elevation_pub*|*viz_helper*|*drive_ocs2*) LEFT="$LEFT $q";; esac
done
if [ -n "${LEFT// /}" ]; then echo "STILL RUNNING: $LEFT"; exit 1; fi
echo "OCS2 stack clean"
