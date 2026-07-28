cmake_minimum_required(VERSION 3.8)
project(qfn_maps)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    maps
    routes
    launch
    config
    xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
