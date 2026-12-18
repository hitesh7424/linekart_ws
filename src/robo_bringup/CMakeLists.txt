cmake_minimum_required(VERSION 3.10)
project(robo_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_test(
    NAME test_workspace_integration
    COMMAND /usr/bin/python3 -m unittest discover -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p "test_*.py" -v
  )
endif()

ament_package()
