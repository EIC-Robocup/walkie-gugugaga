cmake_minimum_required(VERSION 3.12)
project(walkie_workshop_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(starter_node src/starter_node.cpp)
ament_target_dependencies(starter_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  trajectory_msgs
)

install(TARGETS
  starter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
