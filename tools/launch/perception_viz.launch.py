"""perception_viz.launch.py — STANDALONE perception visualization (no OCS2 controller needed).

Shows, in RViz, the go2 robot model + the rough-terrain elevation map (one flat color) + the
convex plane decomposition regions (green), driven by a synthetic /odom that parks/sweeps the
robot through the course. This isolates the PERCEPTION pipeline from the (currently broken)
DDS-hardware/MPC link so it can be seen live alongside the MuJoCo sim window.

  scene:=<xml>   MuJoCo scene the elevation source samples (default flat)
  x:=<m>         robot x to hold at (default 3.0 = staircase); use sweep:=1 to sweep instead
  sweep:=1       sweep 0.5->14 m in a loop instead of holding
"""
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch_ros.actions import Node

HOME = os.path.expanduser("~")
WS = os.path.join(HOME, "ocs2_ws")


def setup(context, *a, **k):
    scene = context.launch_configurations.get("scene", "")
    x = context.launch_configurations.get("x", "3.0")
    sweep = context.launch_configurations.get("sweep", "0") == "1"

    urdf = xacro.process_file(
        os.path.join(get_package_share_directory("go2_description"), "xacro", "robot.xacro")).toxml()
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf, "publish_frequency": 20.0}], output="log")

    elev = ["python3", os.path.join(WS, "terrain_elevation_pub.py"), "--size=6.0"]
    if scene:
        elev.append(f"--scene={scene}")
    elevation = ExecuteProcess(cmd=elev, output="log")

    convex = Node(package="convex_plane_decomposition_ros",
                  executable="convex_plane_decomposition_ros_node",
                  parameters=[os.path.join(WS, "perceptive_convex.yaml")],
                  remappings=[("/planar_terrain", "/convex_plane_decomposition_ros/planar_terrain")],
                  output="log")

    # robot pose + joints come from the sim's ground truth via the UDP bridge (sim_state_ros.py),
    # so RViz mirrors the MuJoCo robot. (Start sim_state_udp.py in env_mujoco separately.)
    bridge = ExecuteProcess(cmd=["python3", os.path.join(WS, "sim_state_ros.py")], output="log")

    helper = ExecuteProcess(cmd=["python3", os.path.join(WS, "viz_helper.py")], output="log")

    rviz = Node(package="rviz2", executable="rviz2", name="rviz_perceptive",
                arguments=["-d", os.path.join(WS, "perceptive_viz.rviz")], output="log")

    return [rsp, elevation, convex, bridge, helper, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value=""),
        DeclareLaunchArgument("x", default_value="3.0"),
        DeclareLaunchArgument("sweep", default_value="0"),
        OpaqueFunction(function=setup),
    ])
