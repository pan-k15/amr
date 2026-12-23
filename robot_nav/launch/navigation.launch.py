"""Navigation on a saved map: localization (robot_slam) + Nav2 + costmap filters + docking.

ros2 launch robot_nav navigation.launch.py [map:=<maps/NAME.yaml>] [localization:=amcl|slam_toolbox]
        [dock_detection:=apriltag|static] [use_sim_time:=true] [x:=0.0 y:=0.0 yaw:=0.0]

Expects the robot (sim or hardware) to be up: /odom, /imu, /scan_front, /scan_rear, /camera/*.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nav(context):
    pkg = get_package_share_directory("robot_nav")
    params = LaunchConfiguration("params_file").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1")
    detection = LaunchConfiguration("dock_detection").perform(context)
    if detection not in ("apriltag", "static"):
        raise RuntimeError(f"dock_detection:={detection} - expected apriltag or static")
    common = {"use_sim_time": use_sim_time}

    to_nav = [("cmd_vel", "cmd_vel_nav")]
    # (package, executable == node name, remappings)
    servers = [
        ("nav2_controller", "controller_server", to_nav),
        ("nav2_smoother", "smoother_server", []),
        ("nav2_planner", "planner_server", []),
        ("nav2_behaviors", "behavior_server", to_nav),
        ("nav2_velocity_smoother", "velocity_smoother", to_nav),   # cmd_vel_nav -> cmd_vel_smoothed
        ("nav2_collision_monitor", "collision_monitor", []),       # cmd_vel_smoothed -> cmd_vel
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_waypoint_follower", "waypoint_follower", []),
    ]
    nodes = [Node(package=p, executable=e, name=e, output="screen", parameters=[params, common], remappings=r)
             for p, e, r in servers]
    nodes.append(Node(package="opennav_docking", executable="opennav_docking", name="docking_server",
                      output="screen",
                      parameters=[params, common,
                                  {"simple_charging_dock.use_external_detection_pose": detection == "apriltag"}]))
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                      name="lifecycle_manager_navigation", output="screen",
                      parameters=[params, common]))

    # costmap filters: keepout + speed
    masks = os.path.join(pkg, "masks")
    nodes += [
        Node(package="nav2_map_server", executable="map_server", name="keepout_filter_mask_server",
             output="screen", parameters=[params, common,
                                          {"yaml_filename": os.path.join(masks, "keepout_mask.yaml")}]),
        Node(package="nav2_map_server", executable="costmap_filter_info_server",
             name="keepout_costmap_filter_info_server", output="screen", parameters=[params, common]),
        Node(package="nav2_map_server", executable="map_server", name="speed_filter_mask_server",
             output="screen", parameters=[params, common,
                                          {"yaml_filename": os.path.join(masks, "speed_mask.yaml")}]),
        Node(package="nav2_map_server", executable="costmap_filter_info_server",
             name="speed_costmap_filter_info_server", output="screen", parameters=[params, common]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_filters",
             output="screen",
             parameters=[params, common]),
    ]

    if detection == "apriltag":
        nodes += [
            Node(package="apriltag_ros", executable="apriltag_node", name="apriltag", output="screen",
                 parameters=[params, common],
                 remappings=[("image_rect", "/camera/image_raw"), ("camera_info", "/camera/camera_info")]),
            Node(package="robot_nav", executable="tag_to_dock_pose.py", name="tag_to_dock_pose", output="screen",
                 parameters=[params, common]),
        ]
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory("robot_nav")
    slam_pkg = get_package_share_directory("robot_slam")
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(slam_pkg, "maps", "warehouse.yaml")),
        DeclareLaunchArgument("localization", default_value="amcl", choices=["amcl", "slam_toolbox"]),
        DeclareLaunchArgument("dock_detection", default_value="apriltag", choices=["apriltag", "static"],
                              description="apriltag: refine dock pose from the tag; static: dock database pose"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(pkg, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_pkg, "launch", "localization.launch.py")),
            launch_arguments={k: LaunchConfiguration(k) for k in
                              ("localization", "map", "use_sim_time", "x", "y", "yaw")}.items()),
        OpaqueFunction(function=_nav),
    ])
