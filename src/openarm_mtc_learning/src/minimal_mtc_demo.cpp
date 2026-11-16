// Agent 生成的入口脚手架（L4）；Task 的核心逻辑由学员实现。
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <memory>
#include <utility>
#include <map>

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

  auto planer = std::make_shared<mtc::solvers::PipelinePlanner>(node);
  auto moveto = std::make_unique<mtc::stages::MoveTo>("move left joint 1", planer);
  moveto->setGroup("left_arm");
  std::map<std::string, double> goal{
    // TODO 写一项，格式是 {"关节名", 角度}
    {"openarm_left_joint1", 0.1}
  };
  moveto->setGoal(goal);
  
  task->add(std::move(moveto));

  auto result = task->plan(1);
  if (result != moveit::core::MoveItErrorCode::SUCCESS)
  {
    throw std::runtime_error("MTC 未找到任务解");
    return;
  }
  int num_sol = task->solutions().size();
  RCLCPP_INFO(node->get_logger(), "解数量：%d", num_sol);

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
