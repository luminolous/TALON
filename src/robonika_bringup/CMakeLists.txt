cmake_minimum_required(VERSION 3.8)
project(robonika_bringup)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/gps_imu_fusion.py
    scripts/gps_waypoint_nav.py
    scripts/ammo_dropper.py
    scripts/ir_target_detector.py
    scripts/lidar_localization.py
    scripts/lidar_obstacle_avoidance.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
