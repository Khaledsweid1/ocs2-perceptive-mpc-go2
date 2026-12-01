#!/usr/bin/env bash
# one ETH-MPC-on-Go2 trot run; writes /tmp/ocs2/QuadrupedDummyNodeLog.txt on clean exit
set +u
# unset BEFORE sourcing: doing it after strips ROS's own python path and the ros2 CLI
# dies with "No package metadata was found for ros2cli".
unset PYTHONPATH
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source "$HOME/ocs2_ws/install/setup.bash" >/dev/null 2>&1
U=$HOME/ocs2_ws/install/go2_description/share/go2_description/urdf/robot.urdf
rm -f /tmp/ocs2/QuadrupedDummyNodeLog.txt /tmp/r4_done
ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_mpc_node "$U" go2 > /tmp/r4_mpc.log 2>&1 &
MPC=$!
sleep 25
# SIGTERM (timeout's default) is what makes QuadrupedLogger flush its trajectory file;
# SIGINT followed by kill -9 loses it.
timeout 36 ros2 run ocs2_anymal_mpc ocs2_anymal_mpc_dummy_mrt_node "$U" go2 > /tmp/r4_mrt.log 2>&1 &
MRT=$!
sleep 5
/usr/bin/python3 "$HOME/ocs2_ws/drive_eth_go2.py" --gait="${GAIT:-trot}" --vx="${VX:-0.3}" \
    --stand=2 --dur="${DUR:-26}" > /tmp/r4_drv.log 2>&1
wait "$MRT" 2>/dev/null
sleep 3
kill -9 "$MPC" 2>/dev/null
echo DONE > /tmp/r4_done
