#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace
{
void run_grasp_plan(const rclcpp::Node::SharedPtr& /*node*/)
{
  // TODO(学员): 构造方块、写入服务端 PlanningScene 并按 ID 回读核对。
  auto cj_ptr = std::make_shared<moveit_msgs::msg::CollisionObject>;
}
}  // namespace

int main(int argc, char** argv)
{
  int exit_code = EXIT_SUCCESS;
  try {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("openarm_grasp_plan_learning", options);
    run_grasp_plan(node);
  } catch (const std::exception& error) {
    std::cerr << "Grasp planning exercise failed: " << error.what() << '\n';
    exit_code = EXIT_FAILURE;
  } catch (...) {
    std::cerr << "Grasp planning exercise failed with an unknown exception\n";
    exit_code = EXIT_FAILURE;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
