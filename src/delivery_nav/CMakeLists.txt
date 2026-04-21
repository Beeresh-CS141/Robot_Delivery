cmake_minimum_required(VERSION 3.8)
project(delivery_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)

add_executable(delivery_node src/delivery_node.cpp)
ament_target_dependencies(delivery_node
  rclcpp rclcpp_action nav2_msgs nav_msgs std_msgs)

add_executable(marker_node src/marker_node.cpp)
ament_target_dependencies(marker_node
  rclcpp visualization_msgs std_msgs)

add_executable(auto_explore_node src/auto_explore_node.cpp)
ament_target_dependencies(auto_explore_node
  rclcpp geometry_msgs sensor_msgs nav_msgs)

add_executable(parcel_node src/parcel_node.cpp)
ament_target_dependencies(parcel_node
  rclcpp std_msgs geometry_msgs gazebo_msgs)

install(TARGETS
  delivery_node
  marker_node
  auto_explore_node
  parcel_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
