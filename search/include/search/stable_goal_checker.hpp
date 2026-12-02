// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__STABLE_GOAL_CHECKER_HPP_
#define SEARCH__STABLE_GOAL_CHECKER_HPP_

#include <memory>
#include <string>
#include "nav2_controller/plugins/stopped_goal_checker.hpp"
#include "search/goal_stability.hpp"

namespace search
{
class StableGoalChecker : public nav2_controller::StoppedGoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void reset() override;
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;

private:
  rclcpp::Clock::SharedPtr clock_;
  GoalStability stability_;
  bool revalidate_after_reset_ = true;
};
}  // namespace search
#endif  // SEARCH__STABLE_GOAL_CHECKER_HPP_
