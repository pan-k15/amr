"""Gazebo Harmonic + AMR + ros2_control.

ros2 launch robot_simulation sim.launch.py [use_sim:=true] [gui:=true] [world:=<path>]
                                           [x:=0.0 y:=0.0 yaw:=0.0] [payload_mass:=118.0]

use_sim:=true   Gazebo, spawn, ros_gz_bridge, gz_ros2_control (controller_manager runs inside Gazebo).
use_sim:=false  No Gazebo. ros2_control_node with the xacro's hardware_plugin (mock_components by
                default) so a hardware package can swap in a real driver without touching the rest.
Both: robot_state_publisher + joint_state_broadcaster + diff_drive_controller spawners.
"""
import os
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


NVIDIA_EGL = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"


def _nvidia_offload_env(choice):
    """Env vars that make Gazebo render on an NVIDIA dGPU (PRIME render offload).

    On hybrid laptops the desktop runs on the iGPU and Gazebo would render all sensors there
    (shared with the desktop): camera/lidar rates collapse, the depth cloud goes stale and Nav2
    goals abort. auto = use the NVIDIA GPU when nvidia-smi works and its EGL vendor file exists.
    """
    if choice == "default":
        return {}
    available = os.path.isfile(NVIDIA_EGL) and shutil.which("nvidia-smi") is not None and \
        subprocess.run(["nvidia-smi", "-L"], capture_output=True).returncode == 0
    if not available:
        if choice == "nvidia":
            raise RuntimeError("render_gpu:=nvidia but no working NVIDIA driver / EGL vendor file")
        return {}
    return {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "__EGL_VENDOR_LIBRARY_FILENAMES": NVIDIA_EGL}


def _setup(context):
    pkg = get_package_share_directory("robot_simulation")
    use_sim = LaunchConfiguration("use_sim").perform(context).lower() in ("true", "1")
    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1")
    world = LaunchConfiguration("world").perform(context)
    controllers = LaunchConfiguration("controllers_file").perform(context)
    hw_plugin = LaunchConfiguration("hardware_plugin").perform(context)

    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(pkg, "urdf", "amr_sim.urdf.xacro"),
        " use_sim:=", "true" if use_sim else "false",
        " hardware_plugin:=", hw_plugin,
        " controllers_file:=", controllers,
        " payload_mass:=", LaunchConfiguration("payload_mass"),
        " depth_width:=", LaunchConfiguration("depth_width"),
        " depth_height:=", LaunchConfiguration("depth_height"),
    ]), value_type=str)

    actions = [Node(
        package="robot_state_publisher", executable="robot_state_publisher", output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim}],
    )]

    spawner_args = ["--controller-manager", "/controller_manager", "--controller-manager-timeout", "60"]
    jsb = Node(package="controller_manager", executable="spawner", output="screen",
               arguments=["joint_state_broadcaster"] + spawner_args,
               parameters=[{"use_sim_time": use_sim}])
    ddc = Node(package="controller_manager", executable="spawner", output="screen",
               arguments=["diff_drive_controller"] + spawner_args + [
                   "--controller-ros-args", "-r /diff_drive_controller/cmd_vel:=/cmd_vel",
                   "--controller-ros-args", "-r /diff_drive_controller/odom:=/odom"],
               parameters=[{"use_sim_time": use_sim}])
    # diff drive only after the broadcaster is up (avoids racing on a cold controller_manager)
    chain_ddc = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc]))

    if use_sim:
        # package://amr_description/... meshes -> model://amr_description/... needs <prefix>/share on the path
        desc_share_parent = os.path.dirname(get_package_share_directory("amr_description"))
        # Gazebo transport ignores ROS_DOMAIN_ID: two sims on one machine would share /clock, scans...
        # Isolate per ROS domain unless the user already chose a partition.
        gpu_env = _nvidia_offload_env(LaunchConfiguration("render_gpu").perform(context))
        partition = os.environ.get("GZ_PARTITION") or f"amr_domain_{os.environ.get('ROS_DOMAIN_ID', '0')}"
        actions += [
            SetEnvironmentVariable("GZ_PARTITION", partition),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", desc_share_parent),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(pkg, "models")),
            # env vars scoped to the Gazebo processes only (GroupAction scoped=True)
            GroupAction(scoped=True, actions=[
                *[SetEnvironmentVariable(k, v) for k, v in gpu_env.items()],
                LogInfo(msg=f"Gazebo rendering on: {'NVIDIA dGPU (PRIME offload)' if gpu_env else 'default GPU'}"),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
                    launch_arguments={
                        "gz_args": f"-r -v 2 {'' if gui else '-s --headless-rendering '}{world}",
                        "on_exit_shutdown": "true",
                    }.items(),
                ),
            ]),
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge", output="screen",
                 parameters=[{"config_file": os.path.join(pkg, "config", "gz_bridge.yaml"),
                              "use_sim_time": True}]),
        ]
        spawn = Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-name", "amr", "-topic", "robot_description",
                       "-x", LaunchConfiguration("x"), "-y", LaunchConfiguration("y"), "-z", "0.02",
                       "-Y", LaunchConfiguration("yaw")],
            parameters=[{"use_sim_time": True}],
        )
        actions += [spawn, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])), chain_ddc]
    else:
        actions += [
            Node(package="controller_manager", executable="ros2_control_node", output="screen",
                 parameters=[controllers, {"use_sim_time": False}],
                 remappings=[("~/robot_description", "/robot_description")]),
            jsb, chain_ddc,
        ]
    return actions


def generate_launch_description():
    pkg = get_package_share_directory("robot_simulation")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim", default_value="true",
                              description="true: Gazebo + gz_ros2_control; false: ros2_control_node + hardware_plugin"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI (false = headless server)"),
        DeclareLaunchArgument("render_gpu", default_value="auto", choices=["auto", "nvidia", "default"],
                              description="auto: render Gazebo on an NVIDIA dGPU via PRIME offload if present"),
        DeclareLaunchArgument("world", default_value=os.path.join(pkg, "worlds", "warehouse.sdf")),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("payload_mass", default_value="118.0", description="kg added on base_link"),
        DeclareLaunchArgument("depth_width", default_value="160",
                              description="depth image/cloud width (hw: 640; 160 keeps the sim real-time)"),
        DeclareLaunchArgument("depth_height", default_value="120", description="depth image/cloud height (hw: 480)"),
        DeclareLaunchArgument("controllers_file", default_value=os.path.join(pkg, "config", "controllers.yaml")),
        DeclareLaunchArgument("hardware_plugin", default_value="mock_components/GenericSystem",
                              description="ros2_control hardware plugin when use_sim:=false"),
        OpaqueFunction(function=_setup),
    ])
