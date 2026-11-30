"""perceptive_hw.launch.py — OCS2 PERCEPTIVE MPC on the REAL Go2 in the drone cage.

Same controller stack as perceptive_mujoco.launch.py, but the PLANT is the physical
robot: hardware_unitree_sdk2 talks DDS over the cage NIC instead of to unitree_mujoco.

DIFFERENCES FROM THE SIM LAUNCH (these are the whole porting job):
  1. hardware params injected into the URDF: network_interface=eno1, domain=0.
     They are COMMENTED OUT in go2_description/xacro/ros2_control.xacro; injecting
     here keeps the sim path byte-identical.
  2. /odom comes from OptiTrack (cage_terrain/mocap_odom_node), not the simulator.
  3. /odom is rotated TRACKER -> MAP by odom_to_map.py (map_yaw, default 1.5708).
     The staircase XML is authored in the map frame; the cage mocap chain publishes
     tracker-frame odom. Without this the elevation map is sampled 90 deg off.
  4. Terrain is the PREDEFINED cage staircase map (there is no perception on this
     robot in this configuration -- no LiDAR, no depth camera). Same situation as
     the sim, where the map was read from the scene XML.

SAFETY — perception_only:=true is the DEFAULT and is the ONLY zero-torque mode.
  HardwareUnitree::write() publishes a LowCmd EVERY control cycle from joint_*_command_
  with no validity guard, and ros2_control initialises command interfaces to NaN. So
  simply not spawning a controller (observe:=true) still streams commands to the motors.
  perception_only:=true therefore does not start ros2_control_node at all: the robot is
  never addressed, and you can verify in RViz that the convex regions land on the real
  staircase before anything can move.
    perception_only:=true   (default) perception + RViz only, robot untouched
    observe:=true           controller_manager + broadcasters, NO MPC  (NOT torque-free)
    observe:=false          engage the MPC

  MEASURED CAVEAT (2026-11-17): on this staircase's real geometry (8 cm rise /
  15 cm tread) the perceptive MPC does NOT climb in simulation -- it engages the
  steps then slides back and stalls. It completed only the easier 5 cm / 20 cm
  course. Do not expect a traverse; stage flat ground first.

Args:
  observe:=true|false   true (default) = no controller, no torque
  iface:=eno1           cage NIC wired to the robot
  domain:=0             DDS domain of the real robot (sim used 1)
  map_yaw:=1.5708       tracker->map rotation (run_stairs.sh uses 1.5708)
  scene:=<xml>          predefined terrain map, MUST be in the MAP frame
                        (default: scene_cage_stairs.xml -- riser x=0, centre y=+0.5)
  rviz:=true|false
"""
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

HOME = os.path.expanduser("~")
PERC_YAML = os.path.join(HOME, "ocs2_ws", "robot_control_perceptive_hw.yaml")
CONVEX_YAML = os.path.join(HOME, "ocs2_ws", "perceptive_convex.yaml")
ELEV_PUB = os.path.join(HOME, "ocs2_ws", "terrain_elevation_pub.py")
ODOM_MAP = os.path.join(HOME, "ocs2_ws", "odom_to_map.py")
RVIZ = os.path.join(HOME, "ocs2_ws", "perceptive_viz.rviz")
# THE SCENE MUST BE AUTHORED IN THE SAME FRAME AS /odom.
# terrain_elevation_pub.py ray-casts the scene XML at the robot's /odom coordinates
# (it assumes odom == world, see its _sample_scene). On hardware /odom is the MAP frame
# after odom_to_map.py, and in the cage's map frame the real staircase is at
#     first riser x = 0.00,  centre line y = +0.50
# which is what cage_ws/run_stairs.sh, dt_mpc_bench/bench_profile.py and every
# successful v7 / DT-MPC traverse use. So the hardware scene is scene_cage_stairs.xml.
#
# scene_cage_stairs_real.xml is the SIM variant: identical geometry shifted to
# x = 1.00, y = 0.00 so the robot, which spawns at the origin in unitree_mujoco, gets a
# 1 m run-up along its spawn line. Using it on hardware would place the elevation map
# 1 m forward and 0.5 m sideways of the real steps -- the convex regions would be
# decomposed over empty floor. (The 2026-11-17 zero-torque check saw "elevation max
# 0.320" and concluded the map was live, which it was; it did not check WHERE.)
DEFAULT_SCENE = os.path.join(HOME, "unitree_mujoco", "unitree_robots", "go2",
                             "scene_cage_stairs.xml")


def launch_setup(context, *args, **kwargs):
    lc = context.launch_configurations
    observe = lc.get("observe", "true") == "true"
    iface = lc.get("iface", "eno1")
    domain = lc.get("domain", "0")
    map_yaw = lc.get("map_yaw", "1.5708")
    scene = lc.get("scene", DEFAULT_SCENE)

    pkg_path = get_package_share_directory("go2_description")
    urdf = xacro.process_file(os.path.join(pkg_path, "xacro", "robot.xacro")).toxml()

    # Inject the hardware params. ros2_control.xacro ships them commented out, so the
    # plugin would otherwise fall back to its defaults and talk on the wrong NIC/domain.
    inject = (f"<param name=\"domain\">{domain}</param>"
              f"<param name=\"network_interface\">{iface}</param>"
              f"<param name=\"show_foot_force\">true</param>")
    needle = "<plugin>hardware_unitree_sdk2/HardwareUnitree</plugin>"
    if needle not in urdf:
        raise RuntimeError("hardware plugin tag not found in URDF -- cannot inject NIC/domain")
    urdf = urdf.replace(needle, needle + inject, 1)

    # perception_only:=true -> the ONLY genuinely zero-torque mode.
    # HardwareUnitree::write() publishes a LowCmd EVERY control cycle from
    # joint_*_command_ with no validity guard, and ros2_control initialises command
    # interfaces to NaN. So merely declining to spawn a controller still streams
    # commands (NaN kp/kd/tau) to the motors. The only safe way to verify the
    # perception/frame chain on a live robot is to not run ros2_control_node at all.
    perception_only = lc.get("perception_only", "true") == "true"

    nodes = []
    nodes.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                      parameters=[{"publish_frequency": 20.0, "use_tf_static": True,
                                   "robot_description": urdf, "ignore_timestamp": True}]))
    if not perception_only:
        nodes.append(Node(package="controller_manager", executable="ros2_control_node",
                          parameters=[PERC_YAML],
                          remappings=[("~/robot_description", "/robot_description")],
                          output="both"))
    # Pin the control loop away from RViz/perception load (same reason as the sim launch:
    # starvation from background load caused deterministic falls).
    if not perception_only:
        nodes.append(ExecuteProcess(
        cmd=["bash", "-c",
             "for i in $(seq 1 15); do p=$(pgrep -x ros2_control_node | head -1); "
             "[ -n \"$p\" ] && taskset -a -cp 0-7 $p >/dev/null 2>&1; sleep 2; done"],
            output="log"))

    if not perception_only:
        jsb = Node(package="controller_manager", executable="spawner",
                   arguments=["joint_state_broadcaster", "--controller-manager",
                              "/controller_manager"])
        imu = Node(package="controller_manager", executable="spawner",
                   arguments=["imu_sensor_broadcaster", "--controller-manager",
                              "/controller_manager"])
        nodes.append(jsb)
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[imu])))
        if not observe:
            # Engage the MPC. NOTE: observe:=true only withholds THIS spawner -- it does
            # NOT make the run torque-free, because HardwareUnitree::write() streams a
            # LowCmd every cycle regardless (see perception_only above). Use
            # perception_only:=true for a genuinely zero-torque run.
            ocs2 = Node(package="controller_manager", executable="spawner",
                        arguments=["ocs2_quadruped_controller", "--controller-manager",
                                   "/controller_manager"])
            nodes.append(RegisterEventHandler(OnProcessExit(target_action=imu, on_exit=[ocs2])))

    # OptiTrack -> /robot_pose -> /odom (tracker frame) -> /odom_map (map frame).
    # The cage pipeline (run_v7_stairs.sh / cage.launch.py) ALREADY starts
    # mocap_odom_node and publishes /odom, so this is OFF by default -- starting a
    # second one would put two publishers on /odom. Pass mocap_odom:=true only when
    # running this launch WITHOUT the cage pipeline.
    if lc.get("mocap_odom", "false") == "true":
        nodes.append(Node(package="cage_terrain", executable="mocap_odom_node",
                          name="mocap_odom", output="screen",
                          parameters=[{"pose_topic": "/robot_pose",
                                       "odom_topic": "/odom_mocap",
                                       "frame_id": "tracker",
                                       "child_frame_id": "base_link"}]))
    nodes.append(ExecuteProcess(
        cmd=["python3", ODOM_MAP, "--ros-args",
             "-p", "in_topic:=/odom_mocap", "-p", "out_topic:=/odom",
             "-p", f"map_yaw:={map_yaw}", "-p", "reliable:=true"], output="screen"))

    # Terrain: predefined cage map, sampled at the MAP-frame pose.
    nodes.append(ExecuteProcess(
        cmd=["python3", ELEV_PUB, "--size=6.0", f"--scene={scene}",
             "--odom-topic=/odom"], output="screen"))
    nodes.append(Node(package="convex_plane_decomposition_ros",
                      executable="convex_plane_decomposition_ros_node",
                      parameters=[CONVEX_YAML],
                      remappings=[("/planar_terrain",
                                   "/convex_plane_decomposition_ros/planar_terrain")],
                      output="screen"))
    nodes.append(ExecuteProcess(
        cmd=["python3", os.path.join(HOME, "ocs2_ws", "viz_helper.py")], output="log"))

    if lc.get("rviz", "true") == "true" and os.path.exists(RVIZ):
        nodes.append(Node(package="rviz2", executable="rviz2", name="rviz_perceptive",
                          arguments=["-d", RVIZ], output="log"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("perception_only", default_value="true",
                              description="ONLY zero-torque mode: no ros2_control_node at all"),
        DeclareLaunchArgument("observe", default_value="true",
                              description="true = broadcasters only, NO controller, NO torque"),
        DeclareLaunchArgument("iface", default_value="eno1"),
        DeclareLaunchArgument("domain", default_value="0"),
        DeclareLaunchArgument("map_yaw", default_value="1.5708"),
        DeclareLaunchArgument("mocap_odom", default_value="false",
                              description="start our own mocap_odom_node (cage pipeline already provides /odom)"),
        DeclareLaunchArgument("scene", default_value=DEFAULT_SCENE),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=launch_setup),
    ])
