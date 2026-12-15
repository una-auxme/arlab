cmake_minimum_required(VERSION 3.22)
project(manipulator_ur_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch srdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/depth_clip_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
