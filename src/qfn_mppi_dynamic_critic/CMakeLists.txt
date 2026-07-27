cmake_minimum_required(VERSION 3.8)
project(qfn_mppi_dynamic_critic)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(xtensor REQUIRED)

add_library(qfn_mppi_dynamic_critic SHARED
  src/dynamic_risk_critic.cpp
)

target_compile_features(qfn_mppi_dynamic_critic PUBLIC cxx_std_17)

ament_target_dependencies(qfn_mppi_dynamic_critic
  nav2_mppi_controller
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
)

target_link_libraries(qfn_mppi_dynamic_critic
  xtensor
)

pluginlib_export_plugin_description_file(
  nav2_mppi_controller
  qfn_mppi_critics.xml
)

install(
  TARGETS qfn_mppi_dynamic_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  FILES qfn_mppi_critics.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  nav2_mppi_controller
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
)

ament_package()
