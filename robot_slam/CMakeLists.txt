cmake_minimum_required(VERSION 3.8)
project(robot_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/scan_merger.py scripts/save_map.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
