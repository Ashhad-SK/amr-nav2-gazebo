cmake_minimum_required(VERSION 3.8)
project(amr_gazebo_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/waypoint_runner.py
  scripts/verify_warehouse_and_waypoints.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
