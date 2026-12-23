"""ONE command for everything.

ros2 launch robot_nav bringup.launch.py
    mode:=mapping|navigation          mapping: sim + EKF + scan merger + slam_toolbox mapping
                                      navigation: sim + localization + Nav2 + filters + docking
    localization:=amcl|slam_toolbox   (navigation only)
    world:=<path.sdf>                 default robot_simulation/worlds/warehouse.sdf
    map:=<path.yaml>                  default robot_slam/maps/warehouse.yaml (navigation only)
    rviz:=true  gui:=true  tasks:=false  dock_detection:=apriltag|static
    use_sim:=true                     false: no Gazebo, ros2_control_node + hardware_plugin
    x:=0.0 y:=0.0 yaw:=0.0            spawn pose == initial pose (world frame == map frame)

tasks:=true also includes robot_tasks/launch/tasks.launch.py. robot_tasks is looked up at runtime only
(robot_tasks depends on robot_nav, not the other way round).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(pkg, launch_file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", launch_file)),
        launch_arguments={k: v for k, v in args.items()}.items())


def _setup(context):
    lc = {k: LaunchConfiguration(k).perform(context) for k in
          ("mode", "localization", "world", "map", "rviz", "gui", "tasks", "dock_detection", "use_sim", "x", "y",
           "yaw")}
    use_sim = lc["use_sim"].lower() in ("true", "1")
    use_sim_time = "true" if use_sim else "false"
    pose = {"x": lc["x"], "y": lc["y"], "yaw": lc["yaw"]}

    actions = [_include("robot_simulation", "sim.launch.py", use_sim=lc["use_sim"], gui=lc["gui"],
                        world=lc["world"], **pose)]

    if lc["mode"] == "mapping":
        stack = [_include("robot_slam", "mapping.launch.py", use_sim_time=use_sim_time)]
    elif lc["mode"] == "navigation":
        stack = [_include("robot_nav", "navigation.launch.py", map=lc["map"], localization=lc["localization"],
                          dock_detection=lc["dock_detection"], use_sim_time=use_sim_time, **pose)]
        if lc["tasks"].lower() in ("true", "1"):
            try:
                get_package_share_directory("robot_tasks")
            except PackageNotFoundError as e:
                raise RuntimeError("tasks:=true but robot_tasks is not built/sourced") from e
            # mission runner waits for Nav2 itself; the delay only keeps the log readable
            stack.append(TimerAction(period=5.0, actions=[
                _include("robot_tasks", "tasks.launch.py", use_sim_time=use_sim_time,
                         localization=lc["localization"])]))
    else:
        raise RuntimeError(f"mode:={lc['mode']} - expected mapping or navigation")

    # Gazebo + controllers first; the estimators wait for TF/topics anyway
    actions.append(TimerAction(period=8.0 if use_sim else 2.0, actions=stack))

    if lc["rviz"].lower() in ("true", "1"):
        actions.append(Node(
            package="rviz2", executable="rviz2", name="rviz2", output="log",
            arguments=["-d", os.path.join(get_package_share_directory("robot_nav"), "rviz", "nav.rviz")],
            parameters=[{"use_sim_time": use_sim}]))
    return actions


def generate_launch_description():
    sim = get_package_share_directory("robot_simulation")
    slam = get_package_share_directory("robot_slam")
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="navigation", choices=["mapping", "navigation"]),
        DeclareLaunchArgument("localization", default_value="amcl", choices=["amcl", "slam_toolbox"]),
        DeclareLaunchArgument("world", default_value=os.path.join(sim, "worlds", "warehouse.sdf")),
        DeclareLaunchArgument("map", default_value=os.path.join(slam, "maps", "warehouse.yaml")),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI"),
        DeclareLaunchArgument("tasks", default_value="false", description="start robot_tasks (navigation mode)"),
        DeclareLaunchArgument("dock_detection", default_value="apriltag", choices=["apriltag", "static"]),
        DeclareLaunchArgument("use_sim", default_value="true"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        OpaqueFunction(function=_setup),
    ])
