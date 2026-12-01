cmake_minimum_required(VERSION 3.8)
project(docklink_uav_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(docklink_interfaces REQUIRED)

add_executable(uav_core_node
  src/uav_core_node.cpp
)

ament_target_dependencies(uav_core_node
  rclcpp
  px4_msgs
  sensor_msgs
  geometry_msgs
  docklink_interfaces
)

install(TARGETS
  uav_core_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
