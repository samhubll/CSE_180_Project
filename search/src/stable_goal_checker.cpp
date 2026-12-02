// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include "search/stable_goal_checker.hpp"

#include <cmath>
#include <stdexcept>
#include "pluginlib/class_list_macros.hpp"

namespace search
{
namespace
{
GoalKey key(const geometry_msgs::msg::Pose & pose)
{
  return {pose.position.x, pose.position.y, pose.position.z, pose.orientation.x,
    pose.orientation.y, pose.orientation.z, pose.orientation.w};
}
bool finite_velocity(const geometry_msgs::msg::Twist & velocity)
{
  return std::isfinite(velocity.linear.x) && std::isfinite(velocity.linear.y) &&
         std::isfinite(velocity.linear.z) && std::isfinite(velocity.angular.x) &&
         std::isfinite(velocity.angular.y) && std::isfinite(velocity.angular.z);
}
}  // namespace

void StableGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  auto node = parent.lock();
  if (!node) {throw std::runtime_error("StableGoalChecker needs its lifecycle parent");}
  // Retain both upstream dynamic callbacks and the upstream tolerance getter.
  nav2_controller::StoppedGoalChecker::initialize(parent, name, costmap);
  clock_ = node->get_clock();
  if (!node->get_parameter("use_sim_time").as_bool() ||
    clock_->get_clock_type() != RCL_ROS_TIME)
  {throw std::runtime_error("StableGoalChecker requires simulated ROS time");}
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = "Continuous inside-and-stopped simulated seconds [0.1,3.0]";
  descriptor.read_only = true;
  const auto parameter = name + ".settle_duration";
  if (!node->has_parameter(parameter)) {
    node->declare_parameter<double>(parameter, 1.0, descriptor);
  } else if (!node->describe_parameter(parameter).read_only) {
    throw std::runtime_error("settle_duration predeclaration must be read-only");
  }
  stability_.set_duration(node->get_parameter(parameter).as_double());
  revalidate_after_reset_ = true;
}

void StableGoalChecker::reset()
{
  nav2_controller::StoppedGoalChecker::reset();
  // Nav2 also resets on same-goal replans. Next query must revalidate everything.
  // An identical new action may retain only recent continuous physical evidence;
  // Search's independent fresh-image, view and home checks are never borrowed.
  revalidate_after_reset_ = true;
}

bool StableGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query,
  const geometry_msgs::msg::Pose & goal, const geometry_msgs::msg::Twist & velocity)
{
  const auto target = key(goal);
  const GoalCriteria criteria{xy_goal_tolerance_, yaw_goal_tolerance_,
    trans_stopped_velocity_, rot_stopped_velocity_, stateful_ ? 1.0 : 0.0,
    symmetric_yaw_tolerance_ ? 1.0 : 0.0};
  bool valid = valid_goal(key(query)) && valid_goal(target) && finite_velocity(velocity);
  for (double value : criteria) {
    valid = valid && std::isfinite(value) && value >= 0;
  }
  // SimpleGoalChecker can latch XY: always check CURRENT distance ourselves.
  valid = valid && std::hypot(query.position.x - goal.position.x,
    query.position.y - goal.position.y) <= xy_goal_tolerance_;
  bool clock_valid = false;
  int64_t now = 0;
  if (clock_) {
    clock_valid = clock_->get_clock_type() == RCL_ROS_TIME && clock_->ros_time_is_active();
    now = clock_->now().nanoseconds();
  }
  const bool qualified = valid &&
    nav2_controller::StoppedGoalChecker::isGoalReached(query, goal, velocity);
  if (revalidate_after_reset_) {
    if (!qualified || !clock_valid || !stability_.can_carry(now, target, criteria)) {
      stability_.clear();
    }
    revalidate_after_reset_ = false;
  }
  return stability_.update(now, clock_valid, qualified, target, criteria);
}
}  // namespace search

PLUGINLIB_EXPORT_CLASS(search::StableGoalChecker, nav2_core::GoalChecker)
