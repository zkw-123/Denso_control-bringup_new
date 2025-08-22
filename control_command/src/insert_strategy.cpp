// src/insert_strategy.cpp
#include "insert_strategy.hpp"

#include <vector>
#include <string>
#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>

// 兼容旧接口：仅距离 -> 默认 20% 速度，沿 J6 局部Z
bool InsertStrategy::execute(moveit::planning_interface::MoveGroupInterface &move_group,
                             rclcpp::Logger logger,
                             double insert_distance)
{
  double percent = 20.0;
  const std::string mode = "joint";  // 默认沿 J6 局部Z
  return InsertStrategy::execute(move_group, logger, insert_distance, percent, mode);
}

// 新接口：距离 + 百分比 + 模式（"joint"|"world"）
bool InsertStrategy::execute(moveit::planning_interface::MoveGroupInterface &move_group,
                             rclcpp::Logger logger,
                             double insert_distance,
                             double percent,
                             const std::string &mode)
{
  if (std::abs(insert_distance) < 1e-9) {
    RCLCPP_WARN(logger, "[InsertStrategy] insert_distance too small, skip.");
    return false;
  }

  // 将 0~100% 映射为 0.0~1.0 的速度缩放
  if (percent <= 0.0) percent = 1.0;
  if (percent > 100.0) percent = 100.0;
  const double velocity_scaling = percent / 100.0;

  if (mode == "world") {
    RCLCPP_INFO(logger, "[InsertStrategy] WorldZ: dist=%.4f m, scale=%.2f", insert_distance, velocity_scaling);
    return executeAlongWorldZ(move_group, logger, insert_distance, velocity_scaling);
  } else {
    RCLCPP_INFO(logger, "[InsertStrategy] JointZ: dist=%.4f m, scale=%.2f", insert_distance, velocity_scaling);
    return executeAlongJointZ(move_group, logger, insert_distance, velocity_scaling);
  }
}

// ====== 私有实现 ======

bool InsertStrategy::executeAlongJointZ(moveit::planning_interface::MoveGroupInterface &move_group,
                                        rclcpp::Logger logger,
                                        double distance,
                                        double velocity_scaling)
{
  // 当前位姿（以末端/J6为参考）
  geometry_msgs::msg::PoseStamped cur = move_group.getCurrentPose();

  // 以 TF 做局部Z正负方向平移
  tf2::Transform T_cur;
  tf2::fromMsg(cur.pose, T_cur);

  tf2::Transform T_off;
  T_off.setIdentity();
  T_off.setOrigin(tf2::Vector3(0.0, 0.0, distance));       // 沿当前工具坐标Z位移

  tf2::Transform T_target = T_cur * T_off;

  // 目标位姿：保持姿态不变，仅更新平移结果
  geometry_msgs::msg::Pose target = cur.pose;
  const tf2::Vector3 p = T_target.getOrigin();
  target.position.x = p.x();
  target.position.y = p.y();
  target.position.z = p.z();

  std::vector<geometry_msgs::msg::Pose> waypoints{target};

  return planAndExecuteCartesian(move_group, logger, waypoints, /*eef_step*/0.005, /*jump_threshold*/0.0)
         ? true : false;
}

bool InsertStrategy::executeAlongWorldZ(moveit::planning_interface::MoveGroupInterface &move_group,
                                        rclcpp::Logger logger,
                                        double distance,
                                        double /*velocity_scaling*/)
{
  geometry_msgs::msg::PoseStamped cur = move_group.getCurrentPose();

  geometry_msgs::msg::Pose target = cur.pose;
  target.position.z += distance;   // 世界坐标Z方向直线

  std::vector<geometry_msgs::msg::Pose> waypoints{target};

  return planAndExecuteCartesian(move_group, logger, waypoints, /*eef_step*/0.005, /*jump_threshold*/0.0)
         ? true : false;
}

bool InsertStrategy::planAndExecuteCartesian(moveit::planning_interface::MoveGroupInterface &move_group,
                                             rclcpp::Logger logger,
                                             const std::vector<geometry_msgs::msg::Pose> &waypoints,
                                             double eef_step,
                                             double jump_threshold)
{
  moveit_msgs::msg::RobotTrajectory traj;
  double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, traj);
  RCLCPP_INFO(logger, "[InsertStrategy] Cartesian path fraction: %.1f%%", fraction * 100.0);

  if (fraction < 0.99) {
    RCLCPP_ERROR(logger, "[InsertStrategy] Cartesian path computation failed (%.1f%%).", fraction * 100.0);
    return false;
  }

  // 时间参数化（速度/加速度使用 move_group 的全局 scaling；此函数本身不再重复改写）
  // 如果你需要在这里强行设置速度，请取消下面三行注释，但一般建议交给 move_group 的 scaling：
  // robot_trajectory::RobotTrajectory rt(move_group.getCurrentState()->getRobotModel(), move_group.getName());
  // rt.setRobotTrajectoryMsg(*move_group.getCurrentState(), traj);
  // trajectory_processing::IterativeParabolicTimeParameterization().computeTimeStamps(rt, 1.0, 1.0), rt.getRobotTrajectoryMsg(traj);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = traj;
  auto res = move_group.execute(plan);
  return (res == moveit::core::MoveItErrorCode::SUCCESS);
}

