cmake_minimum_required(VERSION 3.16)
project(moveit_pick_place)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

set(DEPS rclcpp geometry_msgs shape_msgs moveit_msgs moveit_ros_planning_interface)

# Phase 3: named, joint, pose and Cartesian goals
add_executable(move_arm_demo src/move_arm_demo.cpp)
ament_target_dependencies(move_arm_demo ${DEPS})

# Phase 4: planning scene (table, box, wall) and planning around obstacles
add_executable(scene_demo src/scene_demo.cpp)
target_include_directories(scene_demo PRIVATE include)
ament_target_dependencies(scene_demo ${DEPS})

# Phase 5: pick and place
add_executable(pick_place src/pick_place.cpp)
target_include_directories(pick_place PRIVATE include)
ament_target_dependencies(pick_place ${DEPS})

install(TARGETS move_arm_demo scene_demo pick_place DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# Unit tests for the pure task logic (colcon test)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_task_geometry test/test_task_geometry.cpp)
  target_include_directories(test_task_geometry PRIVATE include)
  ament_target_dependencies(test_task_geometry geometry_msgs)
endif()

ament_package()
