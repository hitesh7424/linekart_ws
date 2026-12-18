cmake_minimum_required(VERSION 3.10)
project(diff_robo_docking)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/docking_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
