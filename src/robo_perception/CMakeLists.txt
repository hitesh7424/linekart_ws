cmake_minimum_required(VERSION 3.10)
project(robo_perception)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/depth_visualizer.py
  scripts/stereo_depth.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
