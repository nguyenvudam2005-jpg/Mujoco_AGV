cmake_minimum_required(VERSION 3.8)
project(agv_odometry)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/odometry_node.py DESTINATION lib/${PROJECT_NAME})

ament_package()
