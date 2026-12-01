cmake_minimum_required(VERSION 3.8)
project(docklink_dock_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(docklink_interfaces REQUIRED)

add_executable(dock_gpsd_bridge_node
  src/dock_gpsd_bridge_node.cpp
)

ament_target_dependencies(dock_gpsd_bridge_node
  rclcpp
  docklink_interfaces
)

add_executable(dock_core_node
  src/dock_core_node.cpp
)

ament_target_dependencies(dock_core_node
  rclcpp
  docklink_interfaces
)

install(TARGETS
  dock_gpsd_bridge_node
  dock_core_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/dock_ubx_bridge_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
