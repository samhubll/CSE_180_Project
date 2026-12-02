// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include "search/mission.hpp"
#include "search/localization_quality.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unistd.h>

namespace search_mission
{

bool close_inherited_descriptors()
{
  return ::close_range(3U, std::numeric_limits<unsigned int>::max(), 0) == 0;
}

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

PoseCorrection map_correction_delta(
  const FrameTransform2D & before, const FrameTransform2D & after,
  double odom_x, double odom_y)
{
  const double inf = std::numeric_limits<double>::infinity();
  for (double value : {before.x, before.y, before.yaw, after.x, after.y, after.yaw,
      odom_x, odom_y})
  {
    if (!std::isfinite(value)) {return {inf, inf};}
  }
  const double yaw = angle_error(after.yaw, before.yaw);
  const double cosine_delta = std::cos(after.yaw) - std::cos(before.yaw);
  const double sine_delta = std::sin(after.yaw) - std::sin(before.yaw);
  // Subtract transformed points algebraically, keeping the common point and
  // avoiding needless subtraction of two large absolute map positions.
  const double dx = (after.x - before.x) + cosine_delta * odom_x - sine_delta * odom_y;
  const double dy = (after.y - before.y) + sine_delta * odom_x + cosine_delta * odom_y;
  const double translation = std::hypot(dx, dy);
  if (!std::isfinite(translation) || !std::isfinite(yaw)) {return {inf, inf};}
  return {translation, yaw};
}

NavigationGoalPolicy navigation_goal_policy(double position_tolerance_m, bool retry)
{
  if (!std::isfinite(position_tolerance_m) || position_tolerance_m <= 0) {
    throw std::invalid_argument("Navigation position tolerance must be finite and positive");
  }
  const double xy = std::min(0.10, position_tolerance_m * (retry ? 0.8 : 0.4));
  if (xy <= 0 || xy >= position_tolerance_m) {
    throw std::invalid_argument("Navigation XY tolerance has no positive inner margin");
  }
  return {xy, kPositionOnlyNavigationYawToleranceRad, std::min(0.10, xy), xy, xy, false, false};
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

AmclAssessment assess_amcl(
  bool valid_header_pose, const std::array<double, 36> & covariance,
  double xy_limit, double yaw_limit)
{
  if (!std::isfinite(xy_limit) || xy_limit <= 0 || xy_limit > 0.25 ||
    !std::isfinite(yaw_limit) || yaw_limit <= 0 || yaw_limit > 0.12)
  {
    return {AmclHealth::Fatal, "invalid_amcl_limits"};
  }
  if (!valid_header_pose) {return {AmclHealth::Fatal, "invalid_amcl_header_or_pose"};}
  for (std::size_t i = 0; i < covariance.size(); ++i) {
    if (!std::isfinite(covariance[i])) {
      return {AmclHealth::Fatal, "nonfinite_covariance_" + std::to_string(i)};
    }
  }
  for (std::size_t i : {0U, 7U, 35U}) {
    if (covariance[i] < -1e-9) {
      return {AmclHealth::Fatal, "negative_planar_variance_" + std::to_string(i)};
    }
  }
  if (covariance[0] > 1.0 || covariance[7] > 1.0 || covariance[35] > 0.48) {
    return {AmclHealth::Fatal, "extreme_planar_variance"};
  }
  if (covariance[0] > xy_limit || covariance[7] > xy_limit || covariance[35] > yaw_limit) {
    return {AmclHealth::Recoverable, "variance_above_readiness_limit"};
  }
  return {AmclHealth::Healthy, "healthy"};
}

ScanAssessment assess_scan_quality(
  bool sufficient, std::size_t support, int64_t source_ns, int64_t now_ns,
  double median_m, double p90_m, double median_limit, double p90_limit)
{
  if (!std::isfinite(median_limit) || median_limit <= 0 || median_limit > 0.20 ||
    !std::isfinite(p90_limit) || p90_limit <= 0 || p90_limit > 0.50)
  {
    return {ScanHealth::Fatal, "invalid_scan_limits"};
  }
  if (source_ns <= 0 || now_ns <= 0 || source_ns > now_ns) {
    return {ScanHealth::Fatal, "invalid_or_future_scan_source"};
  }
  if (now_ns - source_ns > 2000000000LL) {
    return {ScanHealth::Fatal, "stale_scan_source"};
  }
  if (!sufficient || support < 40) {return {ScanHealth::Fatal, "insufficient_scan_support"};}
  if (!std::isfinite(median_m) || !std::isfinite(p90_m) ||
    median_m < 0 || p90_m < 0 || median_m > p90_m)
  {
    return {ScanHealth::Fatal, "invalid_scan_residuals"};
  }
  // A minority of scan endpoints can hit dynamic objects or map boundaries.
  // Permit a stopped, bounded update for any tail within the distance-field
  // diagnostic's 3 m clipping domain, provided the median still agrees.
  // Readiness/resumption below retains the strict 0.20/0.50 m limits.
  if (median_m > 0.50 || p90_m > search_localization::kMaximumResidualDistanceM) {
    return {ScanHealth::Fatal, "extreme_scan_residuals"};
  }
  if (median_m > median_limit || p90_m > p90_limit) {
    return {ScanHealth::Recoverable, "scan_residual_above_readiness_limit"};
  }
  return {ScanHealth::Healthy, "healthy"};
}

void ObservationFence::start(int64_t source_ns)
{
  if (source_ns <= 0) {throw std::invalid_argument("Observation fence needs positive time");}
  cutoff_ns_ = source_ns;
  paused_ = false;
}

void ObservationFence::resume(int64_t source_ns)
{
  if (source_ns <= 0) {throw std::invalid_argument("Observation fence needs positive time");}
  cutoff_ns_ = std::max(cutoff_ns_, source_ns);
  paused_ = false;
}

bool ObservationFence::accepts(int64_t source_ns) const
{
  return !paused_ && cutoff_ns_ > 0 && source_ns > 0 && source_ns >= cutoff_ns_;
}

void RecoveryWindow::begin(
  double wall_sec, int64_t loss_source_ns, double anchor_x, double anchor_y, double anchor_yaw)
{
  if (!std::isfinite(wall_sec) || wall_sec < 0 || loss_source_ns <= 0 ||
    !std::isfinite(anchor_x) || !std::isfinite(anchor_y) || !std::isfinite(anchor_yaw))
  {
    throw std::invalid_argument("Invalid localization-recovery start/anchor");
  }
  begun_ = true;
  request_in_flight_ = false;
  begun_wall_ = wall_sec;
  last_request_wall_ = wall_sec - 1;
  request_started_wall_ = 0;
  anchor_x_ = anchor_x; anchor_y_ = anchor_y; anchor_yaw_ = anchor_yaw;
  loss_source_ns_ = newest_source_ns_ = loss_source_ns;
  healthy_source_floor_ns_ = loss_source_ns;
  first_healthy_ns_ = last_healthy_ns_ = 0;
  requests_ = healthy_count_ = 0;
}

bool RecoveryWindow::observe(AmclHealth health, int64_t source_ns)
{
  if (!begun_ || source_ns <= loss_source_ns_ || source_ns <= newest_source_ns_) {return false;}
  newest_source_ns_ = source_ns;
  if (health != AmclHealth::Healthy) {
    reset_healthy();
    return true;
  }
  if (source_ns < healthy_source_floor_ns_) {return false;}
  if (healthy_count_ == 0) {first_healthy_ns_ = source_ns;}
  ++healthy_count_;
  last_healthy_ns_ = source_ns;
  return true;
}

void RecoveryWindow::reset_healthy()
{
  healthy_count_ = 0;
  first_healthy_ns_ = last_healthy_ns_ = 0;
}

void RecoveryWindow::set_healthy_source_floor(int64_t source_ns)
{
  if (!begun_ || source_ns <= 0 || source_ns < healthy_source_floor_ns_) {
    throw std::invalid_argument("Healthy source floor must be positive and monotonic");
  }
  if (source_ns > healthy_source_floor_ns_) {
    healthy_source_floor_ns_ = source_ns;
    reset_healthy();
  }
}

bool RecoveryWindow::healthy_ready() const
{
  return begun_ && healthy_count_ >= 3 && first_healthy_ns_ > 0 &&
         last_healthy_ns_ - first_healthy_ns_ >= 1000000000LL;
}

bool RecoveryWindow::expired(double wall_sec) const
{
  return !begun_ || !std::isfinite(wall_sec) || wall_sec < begun_wall_ ||
         wall_sec - begun_wall_ >= 30.0;
}

bool RecoveryWindow::cumulative_jump(
  double x, double y, double yaw, double odom_x, double odom_y) const
{
  const auto correction = map_correction_delta(
    {anchor_x_, anchor_y_, anchor_yaw_}, {x, y, yaw}, odom_x, odom_y);
  return !begun_ || !std::isfinite(correction.translation_m) ||
         !std::isfinite(correction.yaw_rad) || correction.translation_m > 0.5 ||
         correction.yaw_rad > 0.35;
}

bool RecoveryWindow::request_due(double wall_sec, bool stopped) const
{
  return begun_ && stopped && !expired(wall_sec) && !request_in_flight_ &&
         requests_ < 10 && wall_sec - last_request_wall_ >= 1.0;
}

void RecoveryWindow::request_started(double wall_sec)
{
  if (!request_due(wall_sec, true)) {
    throw std::logic_error("Localization update is not due or already in flight");
  }
  ++requests_;
  request_in_flight_ = true;
  request_started_wall_ = last_request_wall_ = wall_sec;
}

bool RecoveryWindow::request_timed_out(double wall_sec) const
{
  return request_in_flight_ && (!std::isfinite(wall_sec) || wall_sec < request_started_wall_ ||
         wall_sec - request_started_wall_ >= 1.0);
}

bool recovery_attempt_available(
  std::size_t prior_failed_attempts, std::size_t max_attempts,
  std::size_t recoveries_for_work)
{
  return recoveries_for_work == 0 && max_attempts > 1 &&
         prior_failed_attempts < max_attempts - 1;
}

ResumeKind recovery_resume_kind(const std::string & original_state, const std::string & action)
{
  if (original_state == "traveling" || original_state == "returning_home") {
    return ResumeKind::Navigate;
  }
  if (original_state == "turning") {return ResumeKind::Turn;}
  if (original_state == "arrival_verification" || original_state == "settling" ||
    original_state == "collecting_views")
  {
    return ResumeKind::VerifyArrival;
  }
  if (original_state == "draining_delayed_observations") {return ResumeKind::Drain;}
  if (original_state == "recovery") {
    if (action == "navigate") {return ResumeKind::Navigate;}
    if (action == "spin") {return ResumeKind::Turn;}
  }
  return ResumeKind::Fail;
}

}  // namespace search_mission
