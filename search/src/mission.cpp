// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include "search/mission.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace search_mission
{

bool finite_pose(const PoseSample & pose)
{
  return pose.source_ns > 0 && std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.yaw) && std::isfinite(pose.linear_speed) &&
         std::isfinite(pose.angular_speed);
}

double angle_error(double actual, double intended)
{
  constexpr double tau = 6.28318530717958647692;
  return std::abs(std::remainder(actual - intended, tau));
}

ViewEvidence::ViewEvidence(const ViewPolicy & policy)
: policy_(policy)
{
  if (!std::isfinite(policy.heading_tolerance_rad) || policy.heading_tolerance_rad <= 0 ||
    policy.heading_tolerance_rad > 3.14159265358979323846 ||
    !std::isfinite(policy.max_linear_speed_mps) || policy.max_linear_speed_mps < 0 ||
    !std::isfinite(policy.max_angular_speed_rps) || policy.max_angular_speed_rps < 0 ||
    policy.settle_ns < 0 || policy.dwell_ns <= 0 || policy.max_image_age_ns <= 0 ||
    policy.max_current_pose_age_ns <= 0 || policy.max_update_gap_ns <= 0 ||
    policy.minimum_images < 2 ||
    policy.settle_ns > std::numeric_limits<int64_t>::max() - policy.dwell_ns)
  {
    throw std::invalid_argument("Invalid stationary-view policy");
  }
}

void ViewEvidence::begin(const ViewTarget & target, int64_t now_ns)
{
  if (now_ns <= 0 || !std::isfinite(target.x) || !std::isfinite(target.y) ||
    !std::isfinite(target.yaw) || !std::isfinite(target.position_tolerance_m) ||
    target.position_tolerance_m <= 0)
  {
    throw std::invalid_argument("Invalid stationary-view target/start time");
  }
  target_ = target;
  begun_ = true;
  begun_ns_ = now_ns;
  last_update_ns_ = now_ns;
  invalidate("waiting_for_stationary_pose");
}

void ViewEvidence::invalidate(const std::string & reason)
{
  current_valid_ = false;
  stationary_since_ns_ = 0;
  stationary_through_ns_ = 0;
  last_source_ns_ = 0;
  images_ = 0;
  source_stamps_.clear();
  last_reason_ = reason;
}

bool ViewEvidence::in_gate(const PoseSample & pose, std::string * reason) const
{
  if (!finite_pose(pose)) {
    *reason = "nonfinite_or_unstamped_pose";
  } else if (std::hypot(pose.x - target_.x, pose.y - target_.y) >
    target_.position_tolerance_m)
  {
    *reason = "position_gate";
  } else if (angle_error(pose.yaw, target_.yaw) > policy_.heading_tolerance_rad) {
    *reason = "heading_gate";
  } else if (std::abs(pose.linear_speed) > policy_.max_linear_speed_mps ||
    std::abs(pose.angular_speed) > policy_.max_angular_speed_rps)
  {
    *reason = "moving";
  } else {
    return true;
  }
  return false;
}

bool ViewEvidence::update(int64_t now_ns, const PoseSample & current_pose)
{
  if (!begun_) {
    invalidate("not_started");
    return false;
  }
  if (now_ns <= 0 || now_ns < last_update_ns_) {
    invalidate("clock_rewind_or_invalid");
    begun_ns_ = now_ns;
    last_update_ns_ = now_ns;
    return false;
  }
  if (current_valid_ && now_ns - last_update_ns_ > policy_.max_update_gap_ns) {
    last_update_ns_ = now_ns;
    invalidate("pose_update_gap");
    return false;
  }
  last_update_ns_ = now_ns;
  std::string reason;
  if (!in_gate(current_pose, &reason)) {
    invalidate(reason);
    return false;
  }
  if (current_pose.source_ns > now_ns || current_pose.source_ns < begun_ns_ ||
    now_ns - current_pose.source_ns > policy_.max_current_pose_age_ns)
  {
    invalidate("current_pose_time");
    return false;
  }
  if (!current_valid_) {
    stationary_since_ns_ = now_ns;
  }
  current_valid_ = true;
  stationary_through_ns_ = current_pose.source_ns;
  last_reason_ = now_ns <= settled_after_ns() ? "settling" : "collecting";
  return true;
}

int64_t ViewEvidence::settled_after_ns() const
{
  if (!current_valid_ || stationary_since_ns_ <= 0 ||
    stationary_since_ns_ > std::numeric_limits<int64_t>::max() - policy_.settle_ns)
  {
    return 0;
  }
  return stationary_since_ns_ + policy_.settle_ns;
}

bool ViewEvidence::observe(
  int64_t source_ns, const PoseSample & image_time_pose, int64_t arrival_now_ns)
{
  if (!begun_ || !current_valid_ || settled_after_ns() <= 0) {
    last_reason_ = "no_current_valid_view";
    return false;
  }
  if (arrival_now_ns < last_update_ns_ ||
    arrival_now_ns - last_update_ns_ > policy_.max_current_pose_age_ns)
  {
    invalidate("current_pose_not_fresh");
    return false;
  }
  if (source_ns <= 0 || image_time_pose.source_ns != source_ns) {
    last_reason_ = "image_pose_timestamp_mismatch";
    return false;
  }
  if (arrival_now_ns < source_ns || arrival_now_ns - source_ns > policy_.max_image_age_ns) {
    last_reason_ = "stale_or_future_image";
    return false;
  }
  if (source_ns <= settled_after_ns()) {
    last_reason_ = "image_before_settled_view";
    return false;
  }
  if (source_ns <= last_source_ns_) {
    last_reason_ = "duplicate_or_out_of_order_image";
    return false;
  }
  std::string reason;
  if (!in_gate(image_time_pose, &reason)) {
    // A source frame demonstrating motion invalidates the continuity claim,
    // even if a later arrival-time pose has already come to rest.
    invalidate("image_" + reason);
    return false;
  }
  last_source_ns_ = source_ns;
  ++images_;
  source_stamps_.push_back(source_ns);
  last_reason_ = "accepted_processed_image";
  return true;
}

bool ViewEvidence::complete(int64_t now_ns) const
{
  const auto settled = settled_after_ns();
  return current_valid_ && settled > 0 && now_ns >= settled && now_ns >= last_update_ns_ &&
         now_ns - last_update_ns_ <= policy_.max_current_pose_age_ns &&
         now_ns - settled >= policy_.dwell_ns && stationary_through_ns_ >= settled &&
         stationary_through_ns_ - settled >= policy_.dwell_ns &&
         images_ >= policy_.minimum_images;
}

AttemptBudget::AttemptBudget(std::size_t max_attempts)
: max_attempts_(max_attempts)
{
  if (max_attempts == 0) {
    throw std::invalid_argument("Action attempt budget must be positive");
  }
}

AttemptDecision AttemptBudget::finish(ActionOutcome outcome)
{
  if (terminal_) {
    return AttemptDecision::Fail;
  }
  ++attempts_;
  if (outcome == ActionOutcome::Succeeded) {
    terminal_ = true;
    return AttemptDecision::Advance;
  }
  if (outcome == ActionOutcome::Canceled || attempts_ >= max_attempts_) {
    terminal_ = true;
    return AttemptDecision::Fail;
  }
  return AttemptDecision::Retry;
}

void AttemptBudget::reset()
{
  attempts_ = 0;
  terminal_ = false;
}

bool can_complete(const CompletionEvidence & evidence, std::string * reason)
{
  std::string rejected;
  if (evidence.views_required == 0 || evidence.views_completed != evidence.views_required) {
    rejected = "required_views_incomplete";
  } else if (!evidence.home_recorded) {
    rejected = "home_not_recorded";
  } else if (!evidence.localization_epoch_valid) {
    rejected = "home_epoch_invalid";
  } else if (!evidence.home_action_succeeded) {
    rejected = "home_action_not_succeeded";
  } else if (!std::isfinite(evidence.home_xy_tolerance_m) ||
    evidence.home_xy_tolerance_m <= 0 || evidence.home_xy_tolerance_m > 0.25 ||
    !std::isfinite(evidence.home_yaw_tolerance_rad) ||
    evidence.home_yaw_tolerance_rad <= 0 || evidence.home_yaw_tolerance_rad > 0.10)
  {
    rejected = "invalid_home_tolerances";
  } else if (!std::isfinite(evidence.home_xy_error_m) || evidence.home_xy_error_m < 0 ||
    !std::isfinite(evidence.home_yaw_error_rad) || evidence.home_yaw_error_rad < 0 ||
    !std::isfinite(evidence.linear_speed_mps) || !std::isfinite(evidence.angular_speed_rps))
  {
    rejected = "nonfinite_or_invalid_home_measurements";
  } else if (evidence.home_xy_error_m > evidence.home_xy_tolerance_m) {
    rejected = "home_xy_gate";
  } else if (evidence.home_yaw_error_rad > evidence.home_yaw_tolerance_rad) {
    rejected = "home_yaw_gate";
  } else if (std::abs(evidence.linear_speed_mps) > 0.02 ||
    std::abs(evidence.angular_speed_rps) > 0.03)
  {
    rejected = "robot_not_stopped";
  }
  if (reason) {*reason = rejected;}
  return rejected.empty();
}

}  // namespace search_mission
