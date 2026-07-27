cmake_minimum_required(VERSION 3.8)
project(qfn_worlds)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    worlds
    models
    launch
    config
    rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
