cmake_minimum_required(VERSION 3.8)
project(collector_robot_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch models rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
