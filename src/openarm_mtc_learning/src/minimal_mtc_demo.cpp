// Agent 生成的入口脚手架（L4）；Task 的核心逻辑由学员实现。
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <memory>
#include <utility>
#include <map>
#include <string>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/move_to.h>


namespace mtc = moveit::task_constructor;

void run_learning_task(const rclcpp::Node::SharedPtr& node)
{
  // 学员 TODO A1：
  // 1. 创建一个 mtc::Task 对象，自己给 C++ 变量命名。
  auto task = std::make_shared<moveit::task_constructor::Task>();
  // 2. 使用传入的 node，为 Task 加载机器人模型。
  task->loadRobotModel(node);
  // 3. 加载成功后输出日志；失败时应保留错误返回。
  RCLCPP_INFO(node->get_logger(), "完成A1");

  auto current_state = std::make_unique<mtc::stages::CurrentState>("current state");
  task->add(std::move(current_state));  //添加stage

  auto planner = std::make_shared<mtc::solvers::PipelinePlanner>(node);
  auto move_to = std::make_unique<mtc::stages::MoveTo>("move left joint 1", planner);
  move_to->setGroup("left_arm");
  const std::string joint_name = "openarm_left_joint1";
  const std::map<std::string, double> goal{{joint_name, 0.1}};
  move_to->setGoal(goal);
  task->add(std::move(move_to));

  const auto plan_result = task->plan(1);
  if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
  {
    throw std::runtime_error("MTC 未找到任务解");
  }

  const auto& task_solutions = task->solutions();
  if (task_solutions.empty())
  {
    throw std::runtime_error("MTC 任务解集合为空");
  }
  RCLCPP_INFO(node->get_logger(), "解数量：%zu", task_solutions.size());

  const auto& task_solution = task_solutions.front();
  const auto* solution_sequence = dynamic_cast<const mtc::SolutionSequence*>(task_solution.get());
  if (!solution_sequence)
  {
    throw std::runtime_error("MTC 完整解的类型不是 SolutionSequence");
  }

  const auto& sub_solutions = solution_sequence->solutions();
  // 先加入 CurrentState，再加入 MoveTo，所以 MoveTo 的子解位于下标 1。
  const auto* move_to_result = dynamic_cast<const mtc::SubTrajectory*>(sub_solutions.at(1));
  if (!move_to_result)
  {
    throw std::runtime_error("MoveTo 子解的类型不是 SubTrajectory");
  }

  const auto trajectory = move_to_result->trajectory();
  if (!trajectory || trajectory->empty())
  {
    throw std::runtime_error("MoveTo 子解没有可读取的轨迹路点");
  }

  const auto& first_robot_state = trajectory->getFirstWayPoint();
  const auto& last_robot_state = trajectory->getLastWayPoint();
  const double start_angle = first_robot_state.getVariablePosition(joint_name);
  const double end_angle = last_robot_state.getVariablePosition(joint_name);
  const double target_angle = goal.at(joint_name);
  const double end_angle_error = std::abs(end_angle - target_angle);

  RCLCPP_INFO(node->get_logger(),
              "%s 规划首点 %.6f rad，末点 %.6f rad，目标 %.6f rad，末点绝对误差 %.6f rad",
              joint_name.c_str(), start_angle, end_angle, target_angle, end_angle_error);
  
  const auto exec_result = task->execute(*task_solution);
  if (exec_result == moveit_msgs::msg::MoveItErrorCodes::SUCCESS){
    RCLCPP_INFO(node->get_logger(), "轨迹执行成功");
  }else{
    RCLCPP_INFO(node->get_logger(), "轨迹执行失败");
    throw std::runtime_error("轨迹执行失败");
  }
}

int main(int argc, char** argv)
{
  int result = EXIT_SUCCESS;
  try {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("openarm_mtc_learning", options);

    // A1 只读取本节点的模型参数，没有自建订阅、定时器或后台线程。
    // 后续 CurrentState 会用自己的节点处理场景服务调用。
    // Task 放在 run_learning_task 内部，使它的资源先于 node 和 ROS
    // 上下文释放；函数异常也会由下面的 catch 转为非零退出码。
    run_learning_task(node);
  } catch (const std::exception& error) {
    std::cerr << "MTC learning failed: " << error.what() << '\n';
    result = EXIT_FAILURE;
  } catch (...) {
    std::cerr << "MTC learning failed with an unknown exception\n";
    result = EXIT_FAILURE;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
