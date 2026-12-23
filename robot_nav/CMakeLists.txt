cmake_minimum_required(VERSION 3.8)
project(robot_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch masks rviz
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/tag_to_dock_pose.py scripts/gen_masks.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
