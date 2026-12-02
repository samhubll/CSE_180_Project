// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__MISSION_HPP_
#define SEARCH__MISSION_HPP_

#include <array>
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

struct FrameTransform2D
{
  double x;
  double y;
  double yaw;
};

struct PoseCorrection
{
  double translation_m;
  double yaw_rad;
};

// Evaluate both map<-odom transforms at the SAME current base point in odom.
// Raw transform-translation differences depend on the chosen odom origin.
// Invalid inputs/results return infinities so jump guards fail closed.
PoseCorrection map_correction_delta(
  const FrameTransform2D & before, const FrameTransform2D & after,
  double odom_x, double odom_y);

struct NavigationGoalPolicy
{
  double xy_tolerance_m;
  double yaw_tolerance_rad;
  double progress_radius_m;
  double goal_angle_activation_m;
  double path_angle_deactivation_m;
  bool stateful;
  bool goal_angle_enabled;
};

inline constexpr double kPositionOnlyNavigationYawToleranceRad = 3.2;

// GoToPose handles position only; the controller then uses MRTP Spin to align
// the unchanged view/home heading gates. Nav2's 3.2 rad allowance exceeds pi
// and permits every normalized heading; it is not view or home acceptance.
// Reserve inner XY room, keep centimeter progress meaningful, and recheck XY
// without extending the progress deadline. Goal/path angle critics share that
// same inner transition radius so approach guidance has no distance gap.
// Final-heading scoring is disabled during position navigation; MRTP Spin owns
// final alignment. The original enabled value is restored with the other fields.
// A failed Navigate may retry closer to the outer acceptance boundary. This
// changes Nav2's control target only; image-time scan/home gates stay strict.
NavigationGoalPolicy navigation_goal_policy(double position_tolerance_m, bool retry = false);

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

enum class AmclHealth {Healthy, Recoverable, Fatal};

struct AmclAssessment
{
  AmclHealth health;
  std::string reason;
};

// Recoverable means stop and seek legitimate localization updates. It does
// not grant readiness or change the original 0.25/0.12 variance limits.
AmclAssessment assess_amcl(
  bool valid_header_pose, const std::array<double, 36> & covariance,
  double xy_limit = 0.25, double yaw_limit = 0.12);

enum class ScanHealth {Healthy, Recoverable, Fatal};

struct ScanAssessment
{
  ScanHealth health;
  std::string reason;
};

// Moderate map/scan residuals may justify stopped recovery only. Freshness,
// support and the original 0.20/0.50 acceptance limits remain mandatory.
ScanAssessment assess_scan_quality(
  bool sufficient, std::size_t support, int64_t source_ns, int64_t now_ns,
  double median_m, double p90_m, double median_limit = 0.20, double p90_limit = 0.50);

// A resumed localization epoch may retain previously accepted tracks while
// rejecting both queued uncertain images and late arrivals from that interval.
class ObservationFence
{
public:
  void start(int64_t source_ns);
  void pause() {paused_ = true;}
  void resume(int64_t source_ns);
  bool accepts(int64_t source_ns) const;
  int64_t cutoff_ns() const {return cutoff_ns_;}
  bool paused() const {return paused_;}

private:
  int64_t cutoff_ns_ = 0;
  bool paused_ = true;
};

// One bounded stationary-localization recovery. Wall deadlines never reset
// when covariance messages arrive or when the healthy window starts over.
class RecoveryWindow
{
public:
  void begin(
    double wall_sec, int64_t loss_source_ns, double anchor_x, double anchor_y,
    double anchor_yaw);
  bool observe(AmclHealth health, int64_t source_ns);
  void reset_healthy();
  void set_healthy_source_floor(int64_t source_ns);
  int64_t healthy_source_floor_ns() const {return healthy_source_floor_ns_;}
  bool healthy_ready() const;
  bool expired(double wall_sec) const;
  bool cumulative_jump(double x, double y, double yaw, double odom_x, double odom_y) const;
  bool request_due(double wall_sec, bool stopped) const;
  void request_started(double wall_sec);
  void request_finished() {request_in_flight_ = false;}
  bool request_timed_out(double wall_sec) const;
  std::size_t request_count() const {return requests_;}
  std::size_t healthy_count() const {return healthy_count_;}
  int64_t first_healthy_source_ns() const {return first_healthy_ns_;}
  int64_t last_healthy_source_ns() const {return last_healthy_ns_;}

private:
  bool begun_ = false;
  bool request_in_flight_ = false;
  double begun_wall_ = 0, last_request_wall_ = 0, request_started_wall_ = 0;
  double anchor_x_ = 0, anchor_y_ = 0, anchor_yaw_ = 0;
  int64_t loss_source_ns_ = 0, newest_source_ns_ = 0;
  int64_t healthy_source_floor_ns_ = 0;
  int64_t first_healthy_ns_ = 0, last_healthy_ns_ = 0;
  std::size_t requests_ = 0, healthy_count_ = 0;
};

bool recovery_attempt_available(
  std::size_t prior_failed_attempts, std::size_t max_attempts,
  std::size_t recoveries_for_work);

enum class ResumeKind {Navigate, Turn, VerifyArrival, Drain, Fail};
ResumeKind recovery_resume_kind(const std::string & original_state, const std::string & action);

// Call only in the forked child immediately before exec. Preserve stdin/out/err
// and close parent DDS sockets/shared-memory handles. Failure must prevent exec.
bool close_inherited_descriptors();

}  // namespace search_mission

#endif  // SEARCH__MISSION_HPP_
