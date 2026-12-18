cmake_minimum_required(VERSION 3.10)
project(diff_robo_teleop)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/teach_pendant.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
