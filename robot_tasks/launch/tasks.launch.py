"""Missions: fake battery + mission runner (+ optional HTTP API).

ros2 launch robot_tasks tasks.launch.py [use_sim_time:=true] [localization:=amcl|slam_toolbox] [api:=false]
                                        [stations_file:=<yaml>] [tasks_params_file:=<yaml>]
Needs navigation running (robot_nav navigation.launch.py / bringup.launch.py mode:=navigation).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("robot_tasks"), "config")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    params = LaunchConfiguration("tasks_params_file")
    stations = LaunchConfiguration("stations_file")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("localization", default_value="amcl", choices=["amcl", "slam_toolbox"]),
        DeclareLaunchArgument("api", default_value="false", description="also start the FastAPI stub"),
        DeclareLaunchArgument("tasks_params_file", default_value=os.path.join(cfg, "tasks.yaml"),
                              description="unique name: robot_nav uses params_file (leaks into includes)"),
        DeclareLaunchArgument("stations_file", default_value=os.path.join(cfg, "stations.yaml")),
        Node(package="robot_tasks", executable="fake_battery", name="fake_battery", output="screen",
             parameters=[params, {"use_sim_time": use_sim_time}]),
        Node(package="robot_tasks", executable="mission_runner", name="mission_runner", output="screen",
             parameters=[params, {"use_sim_time": use_sim_time, "stations_file": stations,
                                  "localizer": LaunchConfiguration("localization")}]),
        Node(package="robot_tasks", executable="mission_api", name="mission_api", output="screen",
             parameters=[{"use_sim_time": use_sim_time, "stations_file": stations}],
             condition=IfCondition(LaunchConfiguration("api"))),
    ])
