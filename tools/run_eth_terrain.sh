#!/usr/bin/env bash
# ETH perceptive MPC on the Go2, WITH terrain:
#   terrain_elevation_pub (ray-casts a scene XML, centred on /odom)
#     -> /elevation_mapping/elevation_map_raw
#   convex_plane_decomposition_ros_node
#     -> /convex_plane_decomposition_ros/planar_terrain   <- what ETH's TerrainReceiver wants
#   eth_obs_to_odom bridges anymal_mpc_observation -> /odom so the map follows the robot.
set +u
unset PYTHONPATH                                  # BEFORE sourcing, or ros2cli dies
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source "$HOME/ocs2_ws/install/setup.bash" >/dev/null 2>&1
W=$HOME/ocs2_ws
U=$W/install/go2_description/share/go2_description/urdf/robot.urdf
SCENE=${SCENE:-$HOME/unitree_mujoco/unitree_robots/go2/scene_cage_stairs_real.xml}
rm -f /tmp/t_done /tmp/eth_terr_traj.csv
pkill -x ocs2_anymal_mpc 2>/dev/null
pkill -x convex_plane_dec 2>/dev/null
sleep 2; pkill -9 -x ocs2_anymal_mpc 2>/dev/null; sleep 1

/usr/bin/python3 "$W/eth_obs_to_odom.py" > /tmp/t_odom.log 2>&1 &
B=$!
/usr/bin/python3 "$W/terrain_elevation_pub.py" --scene="$SCENE" --size=5.0 --res=0.04 \
    > /tmp/t_elev.log 2>&1 &
E=$!
ros2 run convex_plane_decomposition_ros convex_plane_decomposition_ros_node \
    --ros-args --params-file "$W/perceptive_convex.yaml" \
    -r /planar_terrain:=/convex_plane_decomposition_ros/planar_terrain \
    > /tmp/t_convex.log 2>&1 &
C=$!
ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_mpc_node "$U" go2 > /tmp/t_mpc.log 2>&1 &
M=$!
sleep 25
timeout "${DUR_MRT:-46}" ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_dummy_mrt_node "$U" go2 \
    > /tmp/t_mrt.log 2>&1 &
R=$!
sleep 5
/usr/bin/python3 "$W/drive_eth_go2.py" --gait="${GAIT:-trot}" --vx="${VX:-0.3}" --stand=2 \
    --dur="${DUR:-38}" --log=/tmp/eth_terr_traj.csv > /tmp/t_drv.log 2>&1
wait "$R" 2>/dev/null
sleep 2
kill -9 "$M" "$C" "$E" "$B" 2>/dev/null
echo DONE > /tmp/t_done
