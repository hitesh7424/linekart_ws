cmake_minimum_required(VERSION 3.10)
project(robo_diff_mapping)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/slam_map_sync.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
