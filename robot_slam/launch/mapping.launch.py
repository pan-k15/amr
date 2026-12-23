"""Online mapping: EKF + scan merger + slam_toolbox (async, mapping mode).

ros2 launch robot_slam mapping.launch.py [use_sim_time:=true] [slam_params_file:=<yaml>]
Save the map with: ros2 run robot_slam save_map.sh
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("robot_slam")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("slam_params_file", default_value=os.path.join(pkg, "config", "mapper_async.yaml")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "state_estimation.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items()),
        # slam_toolbox 2.8 is a lifecycle node; the nav2 lifecycle manager configures/activates it (bond on).
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
             parameters=[LaunchConfiguration("slam_params_file"),
                         {"use_sim_time": use_sim_time, "use_lifecycle_manager": True}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_slam",
             output="screen",
             parameters=[os.path.join(pkg, "config", "lifecycle.yaml"),
                         {"use_sim_time": use_sim_time, "node_names": ["slam_toolbox"]}]),
    ])
