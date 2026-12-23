cmake_minimum_required(VERSION 3.8)
project(robot_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config worlds models launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gen_world.py scripts/make_apriltag_texture.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
