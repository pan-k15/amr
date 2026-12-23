# Warehouse AMR Simulation

Simulate an autonomous mobile robot (AMR) in a Gazebo warehouse using ROS 2 and Nav2. Send a goal from RViz, run a pickup and drop-off route, or build a new map with SLAM Toolbox.

The repository includes a [warehouse world](robot_simulation/worlds/warehouse.sdf), a [saved map](robot_slam/maps/warehouse.yaml), and [navigation masks](robot_nav/masks) for keepout areas and speed limits. The mission demo simulates battery drain, docking, charging, and route resumption.

## Build the workspace

These commands assume Ubuntu 24.04 with ROS 2 Jazzy Desktop, Gazebo Harmonic, `colcon`, and an initialized `rosdep` installation.

This repository contains the ROS packages directly. Replace `<repository-url>` with the GitHub clone URL and clone into the `src` directory of a new workspace.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/amr_ws
cd ~/amr_ws
git clone <repository-url> src
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

In each new terminal, run `source ~/amr_ws/install/setup.bash` before using the project.

## Navigate in RViz

```bash
ros2 launch robot_nav bringup.launch.py
```

Gazebo starts first. The launch file waits eight seconds before starting localization and Nav2. Wait for the warehouse map and robot pose to appear in RViz and for Nav2 to become active.

1. Select **Nav2 Goal** in the RViz toolbar.
2. Click a clear spot in a warehouse aisle and drag to set the final heading.
3. Release to send the goal. Follow the planned path in RViz and watch the robot move in Gazebo.

Stop the launch with **Ctrl+C** before switching demos.

## Run the automated mission

```bash
ros2 launch robot_nav bringup.launch.py tasks:=true
```

The mission runner queues the `pickup_drop` route twice. It pauses for three seconds at each station to simulate loading and unloading. The simulated battery starts at 40%. Below 20%, the robot heads to the dock and resumes work once the charge reaches 90%.

Edit [stations.yaml](robot_tasks/config/stations.yaml) to change station poses and routes. Edit [tasks.yaml](robot_tasks/config/tasks.yaml) to adjust the loop count, dwell time, or battery thresholds. Set `default_route` to an empty string to wait for a request on `/mission_request`.

## Map the warehouse

```bash
ros2 launch robot_nav bringup.launch.py mode:=mapping
```

Mapping mode starts state estimation, scan merging, and SLAM Toolbox. Use a separate driving controller to explore the warehouse while watching the map grow in RViz. To save an occupancy grid for AMCL, run this in a second sourced terminal.

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/warehouse_demo" --ros-args -p use_sim_time:=true
```

Stop mapping, then launch navigation with the saved map.

```bash
ros2 launch robot_nav bringup.launch.py map:="$HOME/warehouse_demo.yaml"
```

If you change the warehouse layout or map coordinates, check that the navigation masks, stations, and dock pose still line up with the map.

## Launch options

Append these arguments to `ros2 launch robot_nav bringup.launch.py`. Run the command with `--show-args` to inspect all defaults.

| Argument | Default | Purpose |
| --- | --- | --- |
| `mode` | `navigation` | Switch to `mapping` to build a map. |
| `localization` | `amcl` | Use `slam_toolbox` for localization with a saved pose graph. |
| `dock_detection` | `apriltag` | Use `static` for a fixed dock pose. |
| `tasks` | `false` | Start the mission runner in navigation mode. |
| `gui`, `rviz` | Both `true` | Set either to `false` to disable its window. |
| `world`, `map` | Bundled warehouse | Supply paths to a Gazebo SDF world and a map YAML file. |
| `x`, `y`, `yaw` | All `0.0` | Set the spawn pose and initial localization pose. |

## Packages

| Package | Contents |
| --- | --- |
| [amr_description](amr_description) | Base robot model, meshes, and RViz display launch file |
| [amr_lifter_description](amr_lifter_description) | Lifter variant and RViz configuration |
| [amr_transfer_description](amr_transfer_description) | Transfer variant and RViz configuration |
| [robot_interfaces](robot_interfaces) | `Lift` and `PresentFace` action definitions |
| [robot_simulation](robot_simulation) | Gazebo world, simulated robot, controllers, and ROS–Gazebo bridge |
| [robot_slam](robot_slam) | EKF state estimation, scan merging, mapping, and localization |
| [robot_nav](robot_nav) | Main launch file, Nav2 configuration, filters, and docking |
| [robot_tasks](robot_tasks) | Mission runner, simulated battery, and optional FastAPI service |
