"""Localization on a saved map: EKF + scan merger + (AMCL + map_server | slam_toolbox localization).

ros2 launch robot_slam localization.launch.py [localization:=amcl|slam_toolbox] [map:=<maps/NAME.yaml>]
                                              [x:=0.0 y:=0.0 yaw:=0.0] [use_sim_time:=true]
                                              [state_estimation:=true]

amcl          map_server serves map.yaml on /map, AMCL publishes map -> odom.
slam_toolbox  loads the serialized pose graph next to the yaml (NAME.posegraph/.data, written by
              save_map.sh) and publishes /map and map -> odom itself (no map_server).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    pkg = get_package_share_directory("robot_slam")
    mode = LaunchConfiguration("localization").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1")
    x, y, yaw = (float(LaunchConfiguration(k).perform(context)) for k in ("x", "y", "yaw"))

    if mode == "amcl":
        nodes = [
            Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                 parameters=[os.path.join(pkg, "config", "amcl.yaml"),
                             {"yaml_filename": map_yaml, "use_sim_time": use_sim_time}]),
            Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
                 parameters=[os.path.join(pkg, "config", "amcl.yaml"),
                             {"use_sim_time": use_sim_time,
                              "initial_pose": {"x": x, "y": y, "z": 0.0, "yaw": yaw}}]),
        ]
        managed = ["map_server", "amcl"]
    elif mode == "slam_toolbox":
        posegraph = os.path.splitext(map_yaml)[0]
        if not os.path.isfile(posegraph + ".posegraph"):
            raise RuntimeError(f"{posegraph}.posegraph not found - save the map with `ros2 run robot_slam "
                               "save_map.sh` (it writes the pose graph next to the yaml)")
        nodes = [Node(package="slam_toolbox", executable="localization_slam_toolbox_node", name="slam_toolbox",
                      output="screen",
                      parameters=[os.path.join(pkg, "config", "localization.yaml"),
                                  {"use_sim_time": use_sim_time, "use_lifecycle_manager": True,
                                   "map_file_name": posegraph, "map_start_pose": [x, y, yaw]}])]
        managed = ["slam_toolbox"]
    else:
        raise RuntimeError(f"localization:={mode} - expected amcl or slam_toolbox")

    return nodes + [Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
        output="screen",
        parameters=[os.path.join(pkg, "config", "lifecycle.yaml"),
                    {"use_sim_time": use_sim_time, "node_names": managed}])]


def generate_launch_description():
    pkg = get_package_share_directory("robot_slam")
    return LaunchDescription([
        DeclareLaunchArgument("localization", default_value="amcl", choices=["amcl", "slam_toolbox"]),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "warehouse.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("state_estimation", default_value="true",
                              description="also start EKF + scan merger"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "state_estimation.launch.py")),
            launch_arguments={"use_sim_time": LaunchConfiguration("use_sim_time")}.items(),
            condition=IfCondition(LaunchConfiguration("state_estimation"))),
        OpaqueFunction(function=_setup),
    ])
