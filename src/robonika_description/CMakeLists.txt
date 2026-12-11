cmake_minimum_required(VERSION 3.8)
project(robonika_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz urdf models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
