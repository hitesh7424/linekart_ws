cmake_minimum_required(VERSION 3.10)
project(diff_robo_web_bridge)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/web_control.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
