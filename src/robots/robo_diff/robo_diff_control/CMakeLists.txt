cmake_minimum_required(VERSION 3.10)
project(robo_diff_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/safety_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
