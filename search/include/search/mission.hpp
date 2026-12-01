// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__MISSION_HPP_
#define SEARCH__MISSION_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace search_mission
{

struct PoseSample
{
  double x = 0;
  double y = 0;
  double yaw = 0;
  double linear_speed = 0;
  double angular_speed = 0;
  int64_t source_ns = 0;
};

struct ViewTarget
{
  double x;
  double y;
  double yaw;
  double position_tolerance_m = 0.25;
};

struct ViewPolicy
{
  double heading_tolerance_rad = 0.17453292519943295;
  double max_linear_speed_mps = 0.02;
  double max_angular_speed_rps = 0.03;
  int64_t settle_ns = 500000000LL;
  int64_t dwell_ns = 2000000000LL;
  int64_t max_image_age_ns = 5000000000LL;
  int64_t max_current_pose_age_ns = 300000000LL;
  int64_t max_update_gap_ns = 500000000LL;
  std::size_t minimum_images = 2;
};

bool finite_pose(const PoseSample & pose);
double angle_error(double actual, double intended);

// The caller supplies map<-base and odometry AT the source timestamp for
// observe(). No transform lookup or arrival-pose substitution occurs here.
// Empty detection arrays deliberately use the same processed-image path.
class ViewEvidence
{
public:
  explicit ViewEvidence(const ViewPolicy & policy = {});
  void begin(const ViewTarget & target, int64_t now_ns);
  bool update(int64_t now_ns, const PoseSample & current_pose);
  bool observe(int64_t source_ns, const PoseSample & image_time_pose, int64_t arrival_now_ns);
  bool complete(int64_t now_ns) const;
  void invalidate(const std::string & reason);
  std::size_t images() const {return images_;}
  int64_t stationary_since_ns() const {return stationary_since_ns_;}
  int64_t stationary_through_ns() const {return stationary_through_ns_;}
  int64_t settled_after_ns() const;
  int64_t last_source_ns() const {return last_source_ns_;}
  const std::vector<int64_t> & source_stamps() const {return source_stamps_;}
  const std::string & last_reason() const {return last_reason_;}

private:
  bool in_gate(const PoseSample & pose, std::string * reason) const;
  ViewPolicy policy_;
  ViewTarget target_{0, 0, 0, 0.25};
  bool begun_ = false;
  bool current_valid_ = false;
  int64_t begun_ns_ = 0;
  int64_t last_update_ns_ = 0;
  int64_t stationary_since_ns_ = 0;
  int64_t stationary_through_ns_ = 0;
  int64_t last_source_ns_ = 0;
  std::size_t images_ = 0;
  std::vector<int64_t> source_stamps_;
  std::string last_reason_ = "not_started";
};

enum class ActionOutcome {Succeeded, Rejected, Aborted, Canceled, TimedOut, Unavailable};
enum class AttemptDecision {Advance, Retry, Fail};

// Each finish() consumes an attempt. Only an actual successful action can
// advance; cancellation is terminal and other failures have a fixed budget.
class AttemptBudget
{
public:
  explicit AttemptBudget(std::size_t max_attempts = 2);
  AttemptDecision finish(ActionOutcome outcome);
  void reset();
  std::size_t attempts() const {return attempts_;}

private:
  std::size_t max_attempts_;
  std::size_t attempts_ = 0;
  bool terminal_ = false;
};

struct CompletionEvidence
{
  std::size_t views_required = 0;
  std::size_t views_completed = 0;
  bool home_recorded = false;
  bool localization_epoch_valid = false;
  bool home_action_succeeded = false;
  double home_xy_error_m = std::numeric_limits<double>::quiet_NaN();
  double home_yaw_error_rad = std::numeric_limits<double>::quiet_NaN();
  double home_xy_tolerance_m = 0.25;
  double home_yaw_tolerance_rad = 0.10;
  double linear_speed_mps = std::numeric_limits<double>::quiet_NaN();
  double angular_speed_rps = std::numeric_limits<double>::quiet_NaN();
};

// Person count is deliberately absent: all required views and actual home
// return must pass even in an empty world or after an arbitrary number of finds.
bool can_complete(const CompletionEvidence & evidence, std::string * reason = nullptr);

}  // namespace search_mission

#endif  // SEARCH__MISSION_HPP_
