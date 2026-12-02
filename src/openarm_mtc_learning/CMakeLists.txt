cmake_minimum_required(VERSION 3.16)
project(openarm_mtc_learning)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(minimal_mtc_demo src/minimal_mtc_demo.cpp)
add_executable(grasp_plan_demo src/grasp_plan_demo.cpp)
target_compile_features(minimal_mtc_demo PRIVATE cxx_std_17)
target_compile_features(grasp_plan_demo PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(minimal_mtc_demo PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(grasp_plan_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(minimal_mtc_demo
  rclcpp
  moveit_task_constructor_core
)
ament_target_dependencies(grasp_plan_demo
  rclcpp
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  geometry_msgs
)

install(TARGETS minimal_mtc_demo grasp_plan_demo
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
