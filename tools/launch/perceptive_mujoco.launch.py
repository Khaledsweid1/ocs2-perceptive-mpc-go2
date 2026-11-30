"""perceptive_mujoco.launch.py — OCS2 PERCEPTIVE MPC on the Go2 (unitree_mujoco plant).

Launches, in one shot, the full perceptive pipeline:
  robot_state_publisher + controller_manager (perceptive config, enable_perceptive:=true)
  -> joint_state / imu broadcasters -> ocs2_quadruped_controller (perceptive interface)
  terrain_elevation_pub.py  -> /elevation_mapping/elevation_map_raw
  convex_plane_decomposition_ros_node -> /convex_plane_decomposition_ros/planar_terrain
Start the unitree_mujoco go2 sim first (domain 1 / lo).

Args:  scene:=<path/scene.xml>  (MuJoCo scene the elevation source samples; default FLAT)
"""
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME = os.path.expanduser("~")
PERC_YAML = os.path.join(HOME, "ocs2_ws", "robot_control_perceptive.yaml")
CONVEX_YAML = os.path.join(HOME, "ocs2_ws", "perceptive_convex.yaml")
ELEV_PUB = os.path.join(HOME, "ocs2_ws", "terrain_elevation_pub.py")


def launch_setup(context, *args, **kwargs):
    pkg = "go2_description"
    pkg_path = get_package_share_directory(pkg)
    robot_description = xacro.process_file(os.path.join(pkg_path, "xacro", "robot.xacro")).toxml()
    scene = context.launch_configurations.get("scene", "")

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"publish_frequency": 20.0, "use_tf_static": True,
                            "robot_description": robot_description, "ignore_timestamp": True}])
    # Env vars set before `ros2 launch` do NOT reach the node, so pass them explicitly.
    # fp:=1 enables the foothold constraints (+debug) for experiments.
    fp = context.launch_configurations.get("fp", "0")
    cm_env = {"ENABLE_FP_ONLY": "1", "FP_DEBUG": "1"} if fp == "1" else (
             {"ENABLE_FC_ONLY": "1", "FP_DEBUG": "1"} if fp == "fc" else (
             {"ENABLE_FOOT_PLACEMENT": "1", "FP_DEBUG": "1"} if fp == "both" else {}))
    # OCS2_GDB=1 runs the controller under gdb and prints a full backtrace of the
    # faulting thread. The in-process crash handler only ever flushed frames #3-#9,
    # which is not enough to localise the foot-placement fault.
    _gdb = os.environ.get("OCS2_GDB", "0") == "1"
    # Foothold inset [m], forwarded as an env var because .info/param plumbing for it
    # does not exist. ETH's own terrainMargin is 0.0; 0.04 on a 15 cm stair tread leaves
    # only a 7 cm usable strip, so this needs to be sweepable without a rebuild.
    cm_env = dict(cm_env)
    cm_env["OCS2_FOOTHOLD_MARGIN"] = context.launch_configurations.get("inset", "0.04")
    # foot-position tracking weight; inherited from the calling shell so it can be swept
    # Forward every OCS2_* knob, not just the foot-tracking pair. OCS2_LATERAL_HOLD was
    # added to TargetManager on 2026-11-24 but never forwarded here, so an A/B against it
    # would have run BOTH arms at the default (ON) and "proved" it does nothing. This
    # project has lost time to a launch arg not reaching a node twice already.
    for _k in ("OCS2_FOOT_TRACK_MU", "OCS2_FOOT_TRACK_WZ", "OCS2_LATERAL_HOLD", "OCS2_LATERAL_RATE",
               "OCS2_FOOT_PLACEMENT", "OCS2_FOOT_COLLISION", "OCS2_BODY_SDF"):
        if os.environ.get(_k) is not None:
            cm_env[_k] = os.environ[_k]
    cm = Node(package="controller_manager", executable="ros2_control_node",
              parameters=[PERC_YAML], additional_env=cm_env,
              prefix=("gdb -batch -ex run -ex 'thread apply all bt 25' --args" if _gdb else ""),
              remappings=[("~/robot_description", "/robot_description")], output="both")
    # Pin the control loop to dedicated cores (0-7) so RViz/elevation/convex load can never starve
    # it (that starvation, from accumulated background load, caused the deterministic falls). A launch
    # `prefix` doesn't stick — the controller_manager RT setup resets affinity after exec — so re-pin
    # the running process (all threads, -a) repeatedly for the first ~30 s.
    pin_ctrl = ExecuteProcess(
        cmd=["bash", "-c",
             "for i in $(seq 1 15); do p=$(pgrep -f ros2_control_node | head -1); "
             "[ -n \"$p\" ] && taskset -a -cp 0-7 $p >/dev/null 2>&1; sleep 2; done"],
        output="log")
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"])
    imu = Node(package="controller_manager", executable="spawner",
               arguments=["imu_sensor_broadcaster", "--controller-manager", "/controller_manager"])
    ocs2 = Node(package="controller_manager", executable="spawner",
                arguments=["ocs2_quadruped_controller", "--controller-manager", "/controller_manager"])

    # perception: synthetic elevation source + convex plane decomposition — pinned to cores 8-19,
    # away from the control loop (0-7) and the sim (20-23).
    elev_args = ["python3", ELEV_PUB, "--size=6.0"]
    if scene:
        elev_args.append(f"--scene={scene}")
    elevation = ExecuteProcess(cmd=elev_args, output="screen")
    convex = Node(package="convex_plane_decomposition_ros",
                  executable="convex_plane_decomposition_ros_node",
                  parameters=[CONVEX_YAML],
                  remappings=[("/planar_terrain", "/convex_plane_decomposition_ros/planar_terrain")],
                  output="screen")
    # Recolor the convex segmented-region markers GREEN (/boundaries_green, /insets_green) so the
    # RViz "Convex Regions" display (which subscribes to /boundaries_green) shows the steppable
    # regions in green by default.
    viz_helper = ExecuteProcess(cmd=["python3", os.path.join(HOME, "ocs2_ws", "viz_helper.py")],
                                output="log")

    nodes = [
        rsp, cm, pin_ctrl, jsb,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[imu])),
        RegisterEventHandler(OnProcessExit(target_action=imu, on_exit=[ocs2])),
        elevation, convex, viz_helper,
    ]

    # RViz showing the elevation height map + robot (fixed frame = odom). rviz:=false to disable.
    if context.launch_configurations.get("rviz", "true") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", name="rviz_perceptive",
                          arguments=["-d", os.path.join(HOME, "ocs2_ws", "perceptive_viz.rviz")],
                          output="log"))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="",
                              description="MuJoCo scene the elevation source samples (empty = flat)"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="show RViz with the elevation height map + robot"),
        DeclareLaunchArgument("fp", default_value="0",
                              description="foothold constraints: 0=off, 1=placement, fc=collision, both"),
        DeclareLaunchArgument("inset", default_value="0.04"),
        OpaqueFunction(function=launch_setup),
    ])
