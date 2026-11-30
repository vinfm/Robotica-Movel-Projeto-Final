cmake_minimum_required(VERSION 3.8)
project(collector_robot_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/save_map.sh
    scripts/auto_explore_map.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
