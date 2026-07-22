#!/usr/bin/env python3
"""sim_state_udp.py — read the unitree_mujoco sim's GROUND-TRUTH state over DDS and forward it as
UDP JSON to the ROS-side bridge (sim_state_ros.py).

Runs in env_mujoco (has unitree_sdk2py + cyclonedds). The ROS python has rclpy but not the unitree
DDS, so the two are bridged over localhost UDP. This makes RViz show the robot at the SAME pose as
the MuJoCo window (fixes the RViz-robot-on-stairs vs MuJoCo-robot-on-flat mismatch).

  base pose  <- rt/sportmodestate.position  (world) + rt/lowstate.imu_state.quaternion
  joint q    <- rt/lowstate.motor_state[0..11].q   (unitree motor order FR,FL,RR,RL x hip,thigh,calf)
"""
import socket, json, time
from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_

DEST = ("127.0.0.1", 9871)
state = {"pos": [0.0, 0.0, 0.12], "quat": [1.0, 0.0, 0.0, 0.0], "q": [0.0] * 12, "t": 0.0}


def low_cb(m):
    state["q"] = [float(m.motor_state[i].q) for i in range(12)]
    qq = m.imu_state.quaternion  # [w, x, y, z]
    state["quat"] = [float(qq[0]), float(qq[1]), float(qq[2]), float(qq[3])]


def sport_cb(m):
    p = m.position
    state["pos"] = [float(p[0]), float(p[1]), float(p[2])]


def main():
    ChannelFactoryInitialize(1, "lo")
    ls = ChannelSubscriber("rt/lowstate", LowState_); ls.Init(low_cb, 10)
    ss = ChannelSubscriber("rt/sportmodestate", SportModeState_); ss.Init(sport_cb, 10)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print("sim_state_udp: forwarding sim ground-truth (pose+joints) -> UDP 9871")
    while True:
        state["t"] = time.time()
        try:
            sock.sendto(json.dumps(state).encode(), DEST)
        except Exception:
            pass
        time.sleep(0.02)  # 50 Hz


if __name__ == "__main__":
    main()
