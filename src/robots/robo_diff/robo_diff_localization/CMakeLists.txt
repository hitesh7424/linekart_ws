cmake_minimum_required(VERSION 3.10)
project(robo_diff_localization)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
