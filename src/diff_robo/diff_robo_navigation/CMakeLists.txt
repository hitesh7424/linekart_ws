cmake_minimum_required(VERSION 3.10)
project(diff_robo_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/nav_safety_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
