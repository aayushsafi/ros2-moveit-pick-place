cmake_minimum_required(VERSION 3.16)
project(moveit_pick_place)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(move_arm_demo src/move_arm_demo.cpp)
ament_target_dependencies(move_arm_demo rclcpp geometry_msgs moveit_msgs moveit_ros_planning_interface)

install(TARGETS move_arm_demo DESTINATION lib/${PROJECT_NAME})
ament_package()
