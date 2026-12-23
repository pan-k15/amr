"""EKF (odom -> base_footprint) + scan merger (/scan_front + /scan_rear -> /scan).

ros2 launch robot_slam state_estimation.launch.py [use_sim_time:=true]
Included by mapping.launch.py and localization.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("robot_slam"), "config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[os.path.join(cfg, "ekf.yaml"), {"use_sim_time": use_sim_time}]),
        Node(package="robot_slam", executable="scan_merger.py", name="scan_merger", output="screen",
             parameters=[os.path.join(cfg, "scan_merger.yaml"), {"use_sim_time": use_sim_time}]),
    ])
