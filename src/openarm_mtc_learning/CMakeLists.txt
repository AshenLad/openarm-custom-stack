cmake_minimum_required(VERSION 3.16)
project(openarm_mtc_learning)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)

add_executable(minimal_mtc_demo src/minimal_mtc_demo.cpp)
target_compile_features(minimal_mtc_demo PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(minimal_mtc_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(minimal_mtc_demo
  rclcpp
  moveit_task_constructor_core
)

install(TARGETS minimal_mtc_demo
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
