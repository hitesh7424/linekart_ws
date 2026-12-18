cmake_minimum_required(VERSION 3.10)
project(robo_bot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes models rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/stereo_depth.py
  scripts/teach_pendant.py
  scripts/web_control.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
