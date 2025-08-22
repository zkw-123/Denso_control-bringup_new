#pragma once

#include <string>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class InsertStrategy
{
public:
  // 兼容旧接口：仅给距离，默认 20% 速度，沿 J6 局部 Z
  static bool execute(moveit::planning_interface::MoveGroupInterface &move_group,
                      rclcpp::Logger logger,
                      double insert_distance);

  // 新接口：距离 + 速度百分比 + 模式（"joint" | "world"）
  static bool execute(moveit::planning_interface::MoveGroupInterface &move_group,
                      rclcpp::Logger logger,
                      double insert_distance,
                      double percent,
                      const std::string &mode);

private:
  static bool executeAlongJointZ(moveit::planning_interface::MoveGroupInterface &move_group,
                                 rclcpp::Logger logger,
                                 double insert_distance,
                                 double percent);

  static bool executeAlongWorldZ(moveit::planning_interface::MoveGroupInterface &move_group,
                                 rclcpp::Logger logger,
                                 double insert_distance,
                                 double percent);

  static bool planAndExecuteCartesian(moveit::planning_interface::MoveGroupInterface &move_group,
                                      rclcpp::Logger logger,
                                      const std::vector<geometry_msgs::msg::Pose> &waypoints,
                                      double eef_step,
                                      double jump_threshold);
};

