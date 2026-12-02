#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/planning_scene/planning_scene.hpp>

#include <Eigen/Geometry>
#include <tf2_eigen/tf2_eigen.hpp>

namespace
{
void run_grasp_plan(const rclcpp::Node::SharedPtr& node)
{
  // TODO(学员): 构造方块、写入服务端 PlanningScene 并按 ID 回读核对。
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  shape.dimensions = {0.04,0.04,0.04};

  geometry_msgs::msg::Pose pose; //方块坐标系在 world 中的位置和朝向
  pose.position.x = 0.15;
  pose.position.y = 0.1;
  pose.position.z = 0.35;
  pose.orientation.w = 1.0;

  moveit_msgs::msg::CollisionObject object; 
  object.pose = pose;
  object.primitives.push_back(shape);
  object.id = "stage54_cube";
  object.header.frame_id = "world";
  
  geometry_msgs::msg::Pose shape_pose{}; //方块几何体在 object 坐标系中的位置和朝向
  shape_pose.orientation.w = 1.0;
  object.primitive_poses.push_back(shape_pose);
  object.operation = moveit_msgs::msg::CollisionObject::ADD;

  moveit::planning_interface::PlanningSceneInterface scene;
  if(!scene.applyCollisionObject(object)){
    throw std::runtime_error("方块写入PlanningScene失败");
  }

  const auto objects = scene.getObjects({object.id});
  const auto found = objects.find(object.id);
  if(found == objects.end()){
    throw std::runtime_error("PlanningScene 回读时找不到方块");
  }

  namespace mtc = moveit::task_constructor;
  mtc::Task task("grasp_pose_experiment", true,
    std::make_unique<mtc::Alternatives>("observe candidates"));
  task.loadRobotModel(node);

  auto current = std::make_unique<mtc::stages::CurrentState>("read scene");
  auto generator = std::make_unique<mtc::stages::GenerateGraspPose>("grasp poses");

  generator->setMonitoredStage(current.get());
  generator->setObject(object.id);
  generator->setEndEffector("left_ee");
  generator->setAngleDelta(1.5707963267948966); // pi/2

  moveit_msgs::msg::RobotState pregrasp;
  pregrasp.is_diff = true;
  pregrasp.joint_state.name = {"openarm_left_finger_joint1"};
  pregrasp.joint_state.position = {0.2};
  generator->setPreGraspPose(pregrasp);

  const auto* grasp_stage = generator.get();

  auto ik = std::make_unique<mtc::stages::ComputeIK>("left arm IK",
              std::move(generator));
  
  ik->setGroup("left_arm");
  ik->setEndEffector("left_ee");
  ik->setIKFrame("openarm_left_grasp_frame");
  ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
  ik->setProperty("forwarded_properties", std::set<std::string>{"target_pose"});

  const auto* ik_stage = ik.get();

  task.add(std::move(current));
  task.add(std::move(ik));

  const auto plan_result = task.plan(1);

  if(plan_result != moveit::core::MoveItErrorCode::SUCCESS){
    throw std::runtime_error("plan()规划失败");
  }

  RCLCPP_INFO(node->get_logger(), "抓取候选数：%zu", grasp_stage->solutions().size());

  for(const auto& solution : grasp_stage->solutions()){
    const auto& state = solution->start();
    const auto& properties = state->properties();
    const auto& target = properties.get<geometry_msgs::msg::PoseStamped>("target_pose");

    const auto& q = target.pose.orientation;
    RCLCPP_INFO(node->get_logger(),
              "参考系 %s，四元数 (%.4f, %.4f, %.4f, %.4f)",
              target.header.frame_id.c_str(), q.x, q.y, q.z, q.w);
  }
  
  RCLCPP_INFO(node->get_logger(), "IK 成功解数量：%zu", ik_stage->solutions().size());
  RCLCPP_INFO(node->get_logger(), "IK 失败记录数量：%zu", ik_stage->failures().size());
  RCLCPP_INFO(node->get_logger(), "IK 失败总次数：%zu", ik_stage->numFailures());

  std::size_t ik_index = 0;

  for(const auto& solution : ik_stage->solutions()){
    const auto& end_state = *(solution->end());
    const auto& target = end_state.properties().get<geometry_msgs::msg::PoseStamped>("target_pose");

    const auto& robot_state = end_state.scene()->getCurrentState();
    const auto* group = robot_state.getJointModelGroup("left_arm");

    std::vector<double> joints(group->getVariableCount());
    robot_state.copyJointGroupPositions(group, joints);

    RCLCPP_INFO(node->get_logger(),
                "IK 成功解 %zu：参考系=%s，位置=(%.6f, %.6f, %.6f)",
                ik_index,
                target.header.frame_id.c_str(),
                target.pose.position.x,
                target.pose.position.y,
                target.pose.position.z);
    const auto& q = target.pose.orientation;
    RCLCPP_INFO(node->get_logger(),
                "  四元数=(%.6f, %.6f, %.6f, %.6f)",
                q.x, q.y, q.z, q.w);
 
    for (std::size_t i = 0; i < joints.size(); ++i){
      RCLCPP_INFO(node->get_logger(),
                  "  q[%zu] = %.9f rad", i, joints[i]);
    }
    ++ik_index;

    const Eigen::Isometry3d T_world_tcp_actual =
    robot_state.getGlobalLinkTransform("openarm_left_grasp_frame");

    Eigen::Isometry3d T_object_tcp;
    tf2::fromMsg(target.pose, T_object_tcp);
    const Eigen::Isometry3d T_world_object =
        end_state.scene()->getFrameTransform("stage54_cube");
    const Eigen::Isometry3d T_world_tcp_target = T_world_object * T_object_tcp;

    const double pos_err =
        (T_world_tcp_actual.translation() - T_world_tcp_target.translation()).norm();
    const Eigen::Matrix3d R_err =
        T_world_tcp_actual.rotation() * T_world_tcp_target.rotation().transpose();
    const double ori_err = Eigen::AngleAxisd(R_err).angle();

    RCLCPP_INFO(node->get_logger(),
                "位置误差 %.6f m，朝向误差 %.6f rad", pos_err, ori_err);
  }

  for (const auto& failure : ik_stage->failures()){
    RCLCPP_INFO(node->get_logger(),
                "IK 失败原因：%s", failure->comment().c_str());
  }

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
