// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include "search/mission_controller.hpp"

#include <algorithm>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <fcntl.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "search/perception.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace search_mission
{
// Defined by the small CMake-generated build metadata translation unit.
const char * compiled_source_identity();

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
constexpr std::size_t kMaximumPendingScans = 40;
constexpr int64_t kScanHistoryNs = 2000000000LL;
constexpr int64_t kScanQualityIntervalNs = 500000000LL;
double elapsed(Steady::time_point since)
{
  return std::chrono::duration<double>(Steady::now() - since).count();
}
Json pose_json(const search_coverage::Waypoint & p)
{
  return {{"x", p.x}, {"y", p.y}, {"yaw", p.yaw},
    {"position_tolerance_m", p.position_tolerance_m}};
}
bool finite_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(norm) && std::abs(norm - 1.0) < 0.01;
}
bool correction_reference(
  tf2_ros::Buffer & buffer, int64_t now_ns, double & x, double & y, int64_t & source_ns)
{
  // Latest TF is used only for this fresh control/epoch diagnostic. Person
  // localization and view credit still require exact image-time transforms.
  const auto odom_base = buffer.lookupTransform("odom", "base_link", rclcpp::Time(0));
  source_ns = search_perception::stamp_ns(odom_base.header.stamp);
  x = odom_base.transform.translation.x;
  y = odom_base.transform.translation.y;
  return source_ns > 0 && source_ns <= now_ns && now_ns - source_ns <= 300000000LL &&
         std::isfinite(x) && std::isfinite(y) && finite_quaternion(odom_base.transform.rotation);
}
}  // namespace

Controller::Controller(
  rclcpp::Node & node, tf2_ros::Buffer & tf,
  std::function<SensorHealth()> sensors, std::function<Json()> people,
  std::function<void()> quarantine)
: node_(node), tf_(tf), sensors_(std::move(sensors)), people_(std::move(people)),
  quarantine_(std::move(quarantine))
{
  mode_ = node_.declare_parameter<std::string>("mission_mode", "perception");
  if (mode_ != "perception" && mode_ != "full" && mode_ != "smoke") {
    throw std::runtime_error("mission_mode must be perception, full or smoke");
  }
  enabled_ = mode_ != "perception";
  if (!enabled_) {return;}
  source_identity_ = node_.declare_parameter<std::string>("source_identity",
      compiled_source_identity());
  if (source_identity_ != compiled_source_identity()) {
    throw std::runtime_error("Source identity differs from this binary; rebuild before running");
  }
  output_ = node_.declare_parameter<std::string>("mission_output", "/tmp/cse180-mission.json");
  if (output_.empty() || std::filesystem::exists(output_) ||
    std::filesystem::exists(output_ + ".events.jsonl"))
  {
    throw std::runtime_error("mission_output must be new and nonempty; preserve old evidence");
  }
  const auto parent = std::filesystem::path(output_).parent_path();
  if (!parent.empty()) {std::filesystem::create_directories(parent);}
  events_path_ = output_ + ".events.jsonl";
  std::ofstream probe(events_path_, std::ios::app);
  if (!probe) {throw std::runtime_error("Cannot write mission evidence");}
  route_ = search_coverage::warehouse_waypoints();
  const auto smoke_count = node_.declare_parameter<int>("smoke_waypoints", 2);
  const auto smoke_start = node_.declare_parameter<int>("smoke_start_index", 0);
  if (mode_ == "smoke") {
    if (smoke_count < 1 || smoke_start < 0 ||
      static_cast<std::size_t>(smoke_start + smoke_count) > route_.size())
    {
      throw std::runtime_error("Invalid smoke subset; full always executes entire compiled route");
    }
    route_ = {route_.begin() + smoke_start, route_.begin() + smoke_start + smoke_count};
  }
  const auto validation_goal = node_.declare_parameter<std::vector<double>>(
    "validation_goal_override", std::vector<double>{});
  const auto acknowledge_validation = node_.declare_parameter<bool>(
    "acknowledge_validation", false);
  if (!validation_goal.empty()) {
    if (mode_ != "smoke" || !acknowledge_validation || validation_goal.size() != 3 ||
      !std::all_of(validation_goal.begin(), validation_goal.end(),
      [](double v) {return std::isfinite(v);}))
    {
      throw std::runtime_error(
              "A validation goal requires smoke mode, explicit acknowledgement and finite x/y/yaw");
    }
    // Failure fixture only. Full mode always uses the entire compiled route.
    route_ = {{validation_goal[0], validation_goal[1], validation_goal[2], 0.25}};
  }
  amcl_topic_ = node_.declare_parameter<std::string>("amcl_topic", "/amcl_pose");
  startup_timeout_ = node_.declare_parameter<double>("readiness_wall_timeout_sec", 90.0);
  goal_timeout_ = node_.declare_parameter<double>("goal_wall_timeout_sec", 240.0);
  spin_timeout_ = node_.declare_parameter<double>("spin_wall_timeout_sec", 45.0);
  view_timeout_ = node_.declare_parameter<double>("view_wall_timeout_sec", 20.0);
  clock_timeout_ = node_.declare_parameter<double>("clock_stall_wall_sec", 3.0);
  return_xy_ = node_.declare_parameter<double>("home_xy_tolerance_m", 0.25);
  return_yaw_ = node_.declare_parameter<double>("home_yaw_tolerance_rad", 0.10);
  covariance_xy_ = node_.declare_parameter<double>("max_amcl_xy_variance", 0.25);
  covariance_yaw_ = node_.declare_parameter<double>("max_amcl_yaw_variance", 0.12);
  quality_median_limit_ = node_.declare_parameter<double>("max_scan_map_median_m", 0.20);
  quality_p90_limit_ = node_.declare_parameter<double>("max_scan_map_p90_m", 0.50);
  // Evaluate local map consistency over the measured operating range. Keep
  // farther finite returns as a separate diagnostic: replay showed that
  // distant scene/map disagreement can reject an accurately localized base.
  quality_range_m_ = node_.declare_parameter<double>(
    "scan_quality_range_m", search_coverage::kUsableRangeM);
  max_attempts_ = node_.declare_parameter<int>("max_action_attempts", 2);
  for (double value : {startup_timeout_, goal_timeout_, spin_timeout_, view_timeout_,
      clock_timeout_, return_xy_, return_yaw_, covariance_xy_, covariance_yaw_,
      quality_median_limit_, quality_p90_limit_, quality_range_m_})
  {
    if (!std::isfinite(value) || value <= 0) {
      throw std::runtime_error("Mission deadlines/tolerances must be finite and positive");
    }
  }
  if (quality_range_m_ > 30.0 || max_attempts_ < 1 || max_attempts_ > 3 || return_xy_ > 0.25 ||
    return_yaw_ > 0.10)
  {
    throw std::runtime_error("Invalid scan range/action budget or loose home tolerances");
  }
  char executable[4096];
  const auto length = readlink("/proc/self/exe", executable, sizeof(executable) - 1);
  if (length <= 0) {throw std::runtime_error("Cannot locate installed Navigator worker");}
  executable[length] = '\0';
  worker_path_ = (std::filesystem::path(executable).parent_path() / "navigator_worker").string();
  if (access(worker_path_.c_str(), X_OK) != 0) {
    throw std::runtime_error("navigator_worker is not installed next to search");
  }
  map_subscription_ = node_.create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", rclcpp::QoS(1).reliable().transient_local(),
    [this](const nav_msgs::msg::OccupancyGrid & map) {
      have_map_ = map.header.frame_id == "map" && std::isfinite(map.info.resolution) &&
      map.info.resolution > 0 && map.info.width > 0 && map.info.height > 0 &&
      map.data.size() == static_cast<std::size_t>(map.info.width) * map.info.height &&
      std::any_of(map.data.begin(), map.data.end(), [](int8_t v) {return v == 0;});
      if (have_map_ && !map_distance_) {
        search_localization::Grid grid;
        grid.width = map.info.width; grid.height = map.info.height;
        grid.resolution = map.info.resolution;
        grid.origin_x = map.info.origin.position.x; grid.origin_y = map.info.origin.position.y;
        grid.origin_yaw = tf2::getYaw(map.info.origin.orientation);
        grid.data = map.data;
        map_distance_ = std::make_unique<search_localization::DistanceField>(grid);
        event("localization_map_loaded", {{"width", grid.width}, {"height", grid.height},
          {"resolution", grid.resolution}, {"occupied_cells", map_distance_->occupied_cells()}});
      }
    });
  scan_subscription_ = node_.create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
      queue_scan(std::move(scan));
    });
  amcl_subscription_ = node_.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    amcl_topic_, rclcpp::QoS(10).reliable().transient_local(),
    [this](const geometry_msgs::msg::PoseWithCovarianceStamped & p) {on_amcl(p);});
  odom_subscription_ = node_.create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry & odom) {
      const auto stamp = search_perception::stamp_ns(odom.header.stamp);
      const auto sim = node_.now().nanoseconds();
      if (stamp <= 0 || odom.header.frame_id != "odom" ||
      (sim > 0 && stamp > sim + 100000000LL) ||
      (odom.child_frame_id != "base_footprint" && odom.child_frame_id != "base_link"))
      {
        return;
      }
      if (!odometry_.empty() &&
      stamp <= search_perception::stamp_ns(odometry_.back().header.stamp)) {return;}
      odometry_.push_back(odom);
      while (odometry_.size() > 1000 ||
      stamp - search_perception::stamp_ns(odometry_.front().header.stamp) > 9000000000LL)
      {
        odometry_.pop_front();
      }
    });
  stop_publisher_ = node_.create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  status_publisher_ = node_.create_publisher<std_msgs::msg::String>(
    "/search/mission_status", rclcpp::QoS(1).reliable().transient_local());
  result_publisher_ = node_.create_publisher<std_msgs::msg::String>(
    "/search/mission_result", rclcpp::QoS(1).reliable().transient_local());
  navigate_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    &node_, "/navigate_to_pose");
  spin_client_ = rclcpp_action::create_client<nav2_msgs::action::Spin>(&node_, "/spin");
  parameter_client_ = node_.create_client<rcl_interfaces::srv::SetParameters>(
    "/controller_server/set_parameters");
  get_parameter_client_ = node_.create_client<rcl_interfaces::srv::GetParameters>(
    "/controller_server/get_parameters");
  localization_update_client_ = node_.create_client<std_srvs::srv::Empty>(
    "/request_nomotion_update");
  cancel_service_ = node_.create_service<std_srvs::srv::Trigger>(
    "/search/cancel",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
      cancel("cancel_service");
      response->success = true;
      response->message = "Mission cancelled; outstanding actions cancelled and worker stopped";
    });
  created_ = state_wall_ = clock_wall_ = Steady::now();
  localization_request_wall_ = waiting_log_wall_ = created_ - std::chrono::seconds(10);
  event("configuration", {
      {"mode", mode_}, {"waypoints", route_.size()}, {"headings", 8},
      {"amcl_topic", amcl_topic_}, {"home_xy_tolerance_m", return_xy_},
      {"home_yaw_tolerance_rad", return_yaw_}, {"max_action_attempts", max_attempts_},
      {"clock_stall_wall_sec", clock_timeout_}, {"readiness_wall_timeout_sec", startup_timeout_},
      {"goal_wall_timeout_sec", goal_timeout_}, {"spin_wall_timeout_sec", spin_timeout_},
      {"view_wall_timeout_sec", view_timeout_}, {"max_amcl_xy_variance", covariance_xy_},
      {"worker_fd_policy", "close_range_above_stderr_before_exec"},
      {"view_pose_loss_persistence_wall_sec", 1.0},
      {"view_pose_correction_uses_shared_retry_budget", true},
      {"action_acceptance_wall_timeout_sec", 15.0},
      {"nav2_goal_stateful", false},
      {"nav2_xy_tolerance_fraction", 0.4},
      {"nav2_retry_xy_tolerance_fraction", 0.8},
      {"nav2_xy_tolerance_cap_m", 0.10},
      {"nav2_progress_radius_matches_inner_xy", true},
      {"nav2_path_and_goal_heading_transition_matches_inner_xy", true},
      {"navigation_position_then_spin", true},
      {"heading_feedback_maximum_segment_rad", kMaximumHeadingSegmentRad},
      {"heading_feedback_maximum_segments", kMaximumHeadingSegments},
      {"heading_feedback_wall_timeout_sec", std::min(spin_timeout_, kMaximumHeadingPhaseWallSec)},
      {"heading_feedback_navigation_time_excluded", true},
      {"heading_feedback_maximum_navigation_pauses", max_attempts_},
      {"heading_feedback_overall_wall_limit_sec",
        std::min(spin_timeout_, kMaximumHeadingPhaseWallSec) +
        max_attempts_ * (goal_timeout_ + 5.0)},
      {"nav2_position_phase_yaw_tolerance_rad", navigation_goal_policy(0.25).yaw_tolerance_rad},
      {"nav2_position_phase_goal_angle_critic_enabled",
        navigation_goal_policy(0.25).goal_angle_enabled},
      {"max_amcl_yaw_variance", covariance_yaw_}, {"settle_sim_sec", 0.5},
      {"dwell_sim_sec", 2.0}, {"required_distinct_images", 2},
      {"max_linear_speed_mps", 0.02}, {"max_angular_speed_rps", 0.03},
      {"localization_jump_xy_m", 0.5}, {"localization_jump_yaw_rad", 0.35},
      {"localization_jump_reference", "same_fresh_odom_base_point"},
      {"scan_quality_range_m", quality_range_m_},
      {"full_scan_residuals_retained_as_diagnostic_only", true},
      {"covariance_recovery", {{"wall_timeout_sec", 30.0}, {"maximum_per_view", 1},
          {"eligibility_max_xy_variance", 1.0}, {"eligibility_max_yaw_variance", 0.48},
          {"healthy_source_updates", 3}, {"healthy_source_span_sim_sec", 1.0},
          {"maximum_nomotion_requests", 10}, {"request_cadence_wall_sec", 1.0},
          {"request_response_timeout_wall_sec", 1.0}, {"relaxes_acceptance", false}}},
      {"scan_residual_recovery", {{"eligibility_max_median_m", 0.50},
          {"eligibility_max_p90_m", search_localization::kMaximumResidualDistanceM},
          {"maximum_age_sim_sec", 2.0},
          {"minimum_support", 40}, {"strict_max_median_m", quality_median_limit_},
          {"strict_max_p90_m", quality_p90_limit_}, {"relaxes_acceptance", false}}},
      {"covariance_negative_roundoff_tolerance", 1e-9}, {"source_identity", source_identity_}});
  timer_ = node_.create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
}

Controller::~Controller()
{
  try {
    if (enabled_ && !done_) {cancel("process_shutdown");}
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node_.get_logger(), "Shutdown evidence/ROS error: %s", error.what());
  }
  for (int pid : {worker_pid_, retiring_pid_}) {
    if (pid > 0) {
      kill(-pid, SIGKILL);
      (void)waitpid(pid, nullptr, WNOHANG);
    }
  }
  if (enabled_ && !result_written_) {
    try {
      write_result(final_status_.empty() ? "failed" : final_status_,
        final_reason_.empty() ? "exceptional_shutdown_cleanup_unverified" : final_reason_);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_.get_logger(), "Cannot save exceptional shutdown: %s", error.what());
    }
  }
}

void Controller::event(const std::string & name, Json details)
{
  if (!enabled_) {return;}
  details["event"] = name;
  details["state"] = state_;
  details["sim_ns"] = node_.now().nanoseconds();
  details["wall_elapsed_sec"] = elapsed(created_);
  std::ofstream file(events_path_, std::ios::app);
  file << details.dump() << '\n';
  if (!file) {throw std::runtime_error("Mission evidence write failed");}
  if (name != "processed_image") {
    RCLCPP_INFO(node_.get_logger(), "Mission %s", details.dump().c_str());
  }
}

void Controller::state(const std::string & name)
{
  state_ = name;
  state_wall_ = Steady::now();
  event("state", {{"waypoint", waypoint_ + 1}, {"heading", heading_}});
  std_msgs::msg::String message;
  message.data = Json{{"state", name}, {"waypoint", waypoint_ + 1},
    {"heading", heading_}, {"views_completed", views_completed_},
    {"views_required", route_.size() * 8}}.dump();
  status_publisher_->publish(message);
}

void Controller::on_amcl(const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
{
  const auto stamp = search_perception::stamp_ns(pose.header.stamp);
  const auto & p = pose.pose.pose;
  const auto sim = node_.now().nanoseconds();
  const bool valid_header_pose = pose.header.frame_id == "map" && stamp > 0 &&
    std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
    std::isfinite(p.position.z) && finite_quaternion(p.orientation) &&
    (!home_recorded_ || (stamp <= sim + 100000000LL && sim - stamp <= 60000000000LL));
  const auto assessment = assess_amcl(
    valid_header_pose, pose.pose.covariance, covariance_xy_, covariance_yaw_);
  if (stamp > 0 && stamp < newest_amcl_source_ns_ && assessment.health != AmclHealth::Fatal) {
    event("amcl_rejected", {{"reason", "out_of_order_source"}, {"source_ns", stamp},
        {"newest_source_ns", newest_amcl_source_ns_}, {"frame", pose.header.frame_id},
        {"pose", {p.position.x, p.position.y}}, {"covariance", pose.pose.covariance}});
    return;
  }
  last_amcl_health_ = assessment.health;
  have_amcl_ = assessment.health == AmclHealth::Healthy;
  if (stamp > 0) {newest_amcl_source_ns_ = std::max(newest_amcl_source_ns_, stamp);}
  if (assessment.health != AmclHealth::Fatal) {amcl_ = pose; amcl_ns_ = stamp;}
  if (assessment.health != AmclHealth::Healthy) {
    std::vector<std::size_t> nonfinite;
    for (std::size_t i = 0; i < pose.pose.covariance.size(); ++i) {
      if (!std::isfinite(pose.pose.covariance[i])) {nonfinite.push_back(i);}
    }
    event("amcl_rejected", {{"reason", assessment.reason}, {"source_ns", stamp},
        {"arrival_ns", sim}, {"frame", pose.header.frame_id},
        {"position", {p.position.x, p.position.y, p.position.z}},
        {"quaternion", {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w}},
        {"covariance", pose.pose.covariance}, {"nonfinite_covariance_indices", nonfinite},
        {"strict_xy_variance", covariance_xy_}, {"strict_yaw_variance", covariance_yaw_},
        {"recovery_eligible", assessment.health == AmclHealth::Recoverable}});
  }
  if (done_) {
    if (!result_written_ && final_status_ == "completed" && !have_amcl_) {
      final_status_ = "failed";
      final_reason_ = "localization_lost_during_finalization_" + assessment.reason;
    }
    return;
  }
  if (localization_recovering_) {
    std::string unhealthy;
    if (assessment.health != AmclHealth::Healthy) {
      localization_window_.observe(assessment.health, stamp);
      reset_localization_stability();
    } else if (localization_stopped_ready_ && cancellations_complete() &&
      retiring_pid_ <= 0 && stopped() && ready(unhealthy))
    {
      // Arrival after stopping does not prove an AMCL scan was captured
      // while stopped. Exclude queued source updates from the stopping interval.
      if (stamp >= localization_healthy_source_floor_ns_ && stamp <= sim) {
        localization_window_.observe(assessment.health, stamp);
      }
    } else {
      reset_localization_stability();
    }
    if (assessment.health == AmclHealth::Fatal) {
      fail("invalid_or_uncertain_amcl_" + assessment.reason);
    }
  } else if (home_recorded_ && assessment.health == AmclHealth::Recoverable) {
    begin_localization_recovery(stamp, "amcl_covariance_" + assessment.reason);
  } else if (home_recorded_ && assessment.health == AmclHealth::Fatal) {
    fail("invalid_or_uncertain_amcl_" + assessment.reason);
  }
}

void Controller::reset_localization_stability()
{
  localization_stopped_ready_ = false;
  localization_healthy_source_floor_ns_ = 0;
  localization_window_.reset_healthy();
}

void Controller::begin_localization_recovery(int64_t loss_source_ns, const std::string & trigger)
{
  if (localization_recovering_ || done_) {return;}
  if (!recovery_attempt_available(attempts_, max_attempts_, localization_recoveries_for_work_)) {
    fail("localization_recovery_attempts_exhausted"); return;
  }
  if (!have_map_odom_ || !epoch_consistent()) {
    if (!done_) {fail("localization_recovery_has_no_valid_epoch_anchor");}
    return;
  }
  localization_resume_state_ = state_;
  localization_resume_action_ = action_mode_;
  if (recovery_resume_kind(localization_resume_state_, localization_resume_action_) ==
    ResumeKind::Fail)
  {
    fail("localization_recovery_unknown_resume_state"); return;
  }
  observation_fence_.pause();
  view_.invalidate("localization_uncertain");
  view_pose_bad_ = false;
  view_pose_records_ = Json::array();
  localization_window_.begin(elapsed(created_), loss_source_ns,
    last_map_odom_x_, last_map_odom_y_, last_map_odom_yaw_);
  localization_recovering_ = true;
  localization_stopped_ready_ = false;
  localization_healthy_source_floor_ns_ = 0;
  ++localization_recoveries_for_work_;
  ++localization_recoveries_total_;
  ++attempts_;
  health_bad_ = false;
  recovery_update_future_ = {};
  Json record = {{"loss_source_ns", loss_source_ns}, {"began_sim_ns", node_.now().nanoseconds()},
    {"began_wall_sec", elapsed(created_)}, {"trigger", trigger},
    {"scan_quality", {{"source_ns", quality_ns_}, {"support", map_quality_.support},
        {"finite_hits", map_quality_.finite_hits}, {"known_hits", map_quality_.known_hits},
        {"sufficient", map_quality_.sufficient}, {"median_m", map_quality_.median_m},
        {"p90_m", map_quality_.p90_m},
        {"age_sim_sec", (node_.now().nanoseconds() - quality_ns_) * 1e-9}}},
    {"amcl", {{"source_ns", amcl_ns_}, {"covariance", amcl_.pose.covariance}}},
    {"resume_state", localization_resume_state_},
    {"resume_action", localization_resume_action_}, {"target", pose_json(target_)},
    {"returning_home", returning_}, {"home", pose_json(home_)},
    {"map_odom_anchor", {last_map_odom_x_, last_map_odom_y_, last_map_odom_yaw_}},
    {"people_preserved", people_()}, {"attempts_consumed", attempts_}, {"outcome", "recovering"}};
  localization_recovery_records_.push_back(record);
  event("localization_recovery_started", record);
  if (worker_pid_ > 0 || configuring_) {
    Json interrupted = {{"action", action_mode_}, {"outcome", "localization_uncertainty_pause"},
      {"waypoint", waypoint_ + 1}, {"heading", heading_}, {"target", pose_json(target_)},
      {"wall_sec", worker_pid_ > 0 ? elapsed(action_wall_) : elapsed(state_wall_)}};
    if (configuring_) {interrupted["action"] = "navigate";}
    action_records_.push_back(interrupted);
    event("action_interrupted", interrupted);
  }
  stop_actions();
  state("localization_recovery");
}

void Controller::localization_recovery_tick(int64_t sim_ns)
{
  stop_publisher_->publish(geometry_msgs::msg::Twist());
  const auto wall = elapsed(created_);
  if (localization_window_.expired(wall)) {fail("localization_recovery_wall_timeout"); return;}
  if (retiring_pid_ > 0) {
    const auto reaped = waitpid(retiring_pid_, nullptr, WNOHANG);
    if (reaped == retiring_pid_ || reaped < 0) {retiring_pid_ = -1;}
  }
  try {
    const auto transform = tf_.lookupTransform("map", "odom", rclcpp::Time(0));
    const auto & translation = transform.transform.translation;
    double reference_x = 0, reference_y = 0;
    int64_t reference_ns = 0;
    if (correction_reference(tf_, sim_ns, reference_x, reference_y, reference_ns) &&
      (!finite_quaternion(transform.transform.rotation) ||
      localization_window_.cumulative_jump(translation.x, translation.y,
      tf2::getYaw(transform.transform.rotation), reference_x, reference_y)))
    {
      event("localization_discontinuity", {{"context", "recovery_anchor"},
          {"previous", localization_recovery_records_.back()["map_odom_anchor"]},
          {"current", {translation.x, translation.y, tf2::getYaw(transform.transform.rotation)}},
          {"odom_reference_xy", {reference_x, reference_y}},
          {"odom_reference_source_ns", reference_ns}});
      epoch_invalidated("cumulative_map_odom_jump_during_localization_recovery");
      quarantine_();
      return;
    }
  } catch (const tf2::TransformException &) {
    // The unchanged current-chain watchdog below handles missing TF; no
    // latest transform is substituted for any image localization.
  }
  std::string unhealthy;
  if (!ready(unhealthy, true)) {
    reset_localization_stability();
    if (!health_bad_) {health_bad_ = true; health_bad_wall_ = Steady::now();}
    if (unhealthy == "localization_discontinuity" || elapsed(health_bad_wall_) >= 0.5) {
      fail("localization_recovery_health_" + unhealthy);
    }
    return;
  }
  health_bad_ = false;
  if (!cancellations_complete() || retiring_pid_ > 0 || !stopped()) {
    reset_localization_stability();
    if (elapsed(state_wall_) > 5.0) {fail("localization_recovery_stop_or_cancel_unverified");}
    return;
  }
  std::string strict_failure;
  const bool strictly_ready = ready(strict_failure);
  if (done_) {return;}
  if (!strictly_ready) {
    // Moderate covariance/residual permits only waiting here while stopped.
    // It must erase prior healthy credit, even after three credited updates.
    reset_localization_stability();
  } else if (!localization_stopped_ready_) {
    localization_healthy_source_floor_ns_ = std::max(
      sim_ns, localization_window_.healthy_source_floor_ns());
    localization_window_.set_healthy_source_floor(localization_healthy_source_floor_ns_);
    localization_stopped_ready_ = true;
  }
  if (nominal_update_future_.valid()) {
    if (elapsed(localization_request_wall_) >= 1.0) {
      fail("localization_nominal_update_response_timeout");
    }
    return;
  }
  if (recovery_update_future_.valid()) {
    if (recovery_update_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      const bool acknowledged = static_cast<bool>(recovery_update_future_.get());
      recovery_update_future_ = {};
      localization_window_.request_finished();
      event("localization_nomotion_ack", {{"acknowledged", acknowledged},
          {"request", localization_window_.request_count()}});
      if (!acknowledged) {fail("localization_nomotion_empty_response"); return;}
    } else if (localization_window_.request_timed_out(wall)) {
      fail("localization_nomotion_response_timeout"); return;
    }
  }
  if (strictly_ready && have_amcl_ && localization_window_.healthy_ready() &&
    !recovery_update_future_.valid())
  {
    resume_localization_recovery(sim_ns);
    return;
  }
  if (localization_update_client_->service_is_ready() &&
    localization_window_.request_due(wall, true))
  {
    localization_window_.request_started(wall);
    auto pending = localization_update_client_->async_send_request(
      std::make_shared<std_srvs::srv::Empty::Request>());
    recovery_update_future_ = pending.future.share();
    event("localization_nomotion_requested", {{"request", localization_window_.request_count()},
        {"healthy_sources", localization_window_.healthy_count()},
        {"last_amcl_source_ns", amcl_ns_},
        {"strictly_ready", strictly_ready}, {"strict_wait_reason", strict_failure},
        {"scan_quality", {{"source_ns", quality_ns_}, {"support", map_quality_.support},
            {"median_m", map_quality_.median_m}, {"p90_m", map_quality_.p90_m}}},
        {"covariance_diagonal", {amcl_.pose.covariance[0], amcl_.pose.covariance[7],
            amcl_.pose.covariance[35]}}});
  }
}

void Controller::resume_localization_recovery(int64_t sim_ns)
{
  // The caller already checked the overall deadline, full readiness, source
  // stability, cancellation acknowledgement and fresh stopped odometry.
  std::string unhealthy;
  if (!ready(unhealthy) || !cancellations_complete() || retiring_pid_ > 0 || !stopped()) {
    reset_localization_stability();
    return;
  }
  PoseSample current;
  if (!current_pose(current)) {return;}
  const auto kind = recovery_resume_kind(localization_resume_state_, localization_resume_action_);
  if (kind == ResumeKind::Fail) {fail("localization_recovery_unknown_resume_state"); return;}
  observation_fence_.resume(sim_ns);
  localization_recovering_ = false;
  localization_stopped_ready_ = false;
  health_bad_ = false;
  auto & record = localization_recovery_records_.back();
  record["outcome"] = "recovered";
  record["resumed_sim_ns"] = sim_ns;
  record["resumed_wall_sec"] = elapsed(created_);
  record["new_observation_source_cutoff_ns"] = observation_fence_.cutoff_ns();
  record["healthy_sources"] = localization_window_.healthy_count();
  record["first_healthy_source_ns"] = localization_window_.first_healthy_source_ns();
  record["last_healthy_source_ns"] = localization_window_.last_healthy_source_ns();
  record["healthy_source_floor_ns"] = localization_healthy_source_floor_ns_;
  record["nomotion_requests"] = localization_window_.request_count();
  record["resume_strict_readiness"] = {
    {"verified", true}, {"scan_source_ns", quality_ns_}, {"support", map_quality_.support},
    {"median_m", map_quality_.median_m}, {"p90_m", map_quality_.p90_m},
    {"scan_age_sim_sec", (sim_ns - quality_ns_) * 1e-9},
    {"amcl_source_ns", amcl_ns_}, {"amcl_covariance", amcl_.pose.covariance},
    {"stopped_pose_source_ns", current.source_ns},
    {"linear_speed", current.linear_speed}, {"angular_speed", current.angular_speed}};
  event("localization_recovery_resumed", record);
  switch (kind) {
    case ResumeKind::Navigate: navigate(target_, returning_); break;
    case ResumeKind::Turn:
      begin_heading_alignment();
      break;
    case ResumeKind::VerifyArrival: state("arrival_verification"); break;
    case ResumeKind::Drain:
      drain_start_ = sim_ns;
      state("draining_delayed_observations");
      break;
    default: fail("localization_recovery_unknown_resume_state"); break;
  }
}

void Controller::prune_scans(int64_t now_ns)
{
  while (!pending_scans_.empty()) {
    const auto source = search_perception::stamp_ns(pending_scans_.front().message->header.stamp);
    if (now_ns - source > kScanHistoryNs) {
      ++scan_rejections_["expired"];
    } else if (source <= quality_ns_) {
      ++scan_rejections_["superseded"];
    } else {
      break;
    }
    pending_scans_.pop_front();
  }
}

void Controller::queue_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  ++scans_received_;
  const auto now = node_.now().nanoseconds();
  const auto source = search_perception::stamp_ns(scan->header.stamp);
  if (now <= 0) {++scan_rejections_["clock_not_ready"]; return;}
  if (source <= 0 || scan->header.frame_id.empty()) {
    ++scan_rejections_["source_header"]; return;
  }
  if (source > now) {++scan_rejections_["future_source"]; return;}
  if (now - source > kScanHistoryNs) {++scan_rejections_["stale_arrival"]; return;}
  if (source <= newest_scan_source_ns_) {
    ++scan_rejections_["duplicate_or_out_of_order"]; return;
  }
  if (scan->ranges.empty() || scan->ranges.size() > 20000 ||
    !std::isfinite(scan->angle_min) || !std::isfinite(scan->angle_max) ||
    !std::isfinite(scan->angle_increment) || scan->angle_increment == 0 ||
    !std::isfinite(scan->range_min) || !std::isfinite(scan->range_max) ||
    scan->range_min < 0 || scan->range_max <= scan->range_min ||
    !std::isfinite(scan->time_increment) || scan->time_increment < 0 ||
    !std::isfinite(scan->scan_time) || scan->scan_time < 0)
  {
    ++scan_rejections_["malformed_geometry"]; return;
  }
  newest_scan_source_ns_ = source;
  prune_scans(now);
  if (pending_scans_.size() >= kMaximumPendingScans) {
    pending_scans_.pop_front();
    ++scan_rejections_["queue_overflow"];
  }
  pending_scans_.push_back({std::move(scan), false});
  scan_pending_peak_ = std::max(scan_pending_peak_, pending_scans_.size());
}

void Controller::process_scans(int64_t now_ns)
{
  if (now_ns <= 0) {return;}
  prune_scans(now_ns);
  if (!map_distance_) {return;}
  // Choose the newest eligible scan with an available EXACT source-time TF.
  // A newly arrived scan need not have received its corresponding /tf yet;
  // retain it and try older eligible scans instead of dropping or blocking it.
  for (std::size_t cursor = pending_scans_.size(); cursor > 0; --cursor) {
    auto & pending = pending_scans_[cursor - 1];
    const auto & scan = *pending.message;
    const auto source = search_perception::stamp_ns(scan.header.stamp);
    if (source > now_ns ||
      (quality_ns_ > 0 && source - quality_ns_ < kScanQualityIntervalNs))
    {
      continue;
    }
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_.lookupTransform("map", scan.header.frame_id, rclcpp::Time(source));
    } catch (const tf2::TransformException &) {
      ++scan_tf_wait_attempts_;
      if (!pending.waiting_for_tf) {
        pending.waiting_for_tf = true;
        ++scans_waited_for_tf_;
      }
      if (last_scan_wait_log_ns_ == 0 || now_ns - last_scan_wait_log_ns_ >= 1000000000LL) {
        last_scan_wait_log_ns_ = now_ns;
        event("scan_waiting_for_source_tf", {{"source_ns", source},
            {"age_sim_sec", (now_ns - source) * 1e-9},
            {"pending", pending_scans_.size()}, {"tf_wait_attempts", scan_tf_wait_attempts_}});
      }
      continue;
    }
    const auto & translation = transform.transform.translation;
    if (!finite_quaternion(transform.transform.rotation) ||
      !std::isfinite(translation.x) || !std::isfinite(translation.y) ||
      !std::isfinite(translation.z))
    {
      ++scan_rejections_["invalid_source_tf"];
      pending_scans_.erase(pending_scans_.begin() + static_cast<std::ptrdiff_t>(cursor - 1));
      continue;
    }
    std::vector<search_localization::Hit> hits, full_hits;
    // Use every measured ray. Dropping alternate rays from this 360-ray
    // sensor removed useful support near home; all quality limits stay fixed.
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double range = scan.ranges[i];
      const double minimum = std::max(0.1f, scan.range_min);
      if (!search_localization::in_scan_quality_range(
          range, minimum, scan.range_max, 30.0)) {continue;}
      const double angle = scan.angle_min + i * scan.angle_increment;
      geometry_msgs::msg::PointStamped ray, mapped;
      ray.point.x = range * std::cos(angle); ray.point.y = range * std::sin(angle);
      tf2::doTransform(ray, mapped, transform);
      full_hits.push_back({mapped.point.x, mapped.point.y});
      if (search_localization::in_scan_quality_range(
          range, minimum, scan.range_max, quality_range_m_))
      {
        hits.push_back(full_hits.back());
      }
    }
    map_quality_ = map_distance_->evaluate(hits);
    full_scan_quality_ = map_distance_->evaluate(full_hits);
    sensor_range_max_m_ = scan.range_max;
    quality_range_excluded_hits_ = full_hits.size() - hits.size();
    quality_ns_ = source;
    ++scans_processed_;
    const bool retried = pending.waiting_for_tf;
    if (retried) {++scans_recovered_after_tf_wait_;}
    if (source / 5000000000LL != last_quality_log_ns_ / 5000000000LL) {
      last_quality_log_ns_ = source;
      event("scan_map_quality", {{"source_ns", source}, {"support", map_quality_.support},
          {"finite_hits", map_quality_.finite_hits}, {"known_hits", map_quality_.known_hits},
          {"median_m", map_quality_.median_m}, {"p90_m", map_quality_.p90_m},
          {"quality_range_m", quality_range_m_}, {"sensor_range_max_m", sensor_range_max_m_},
          {"excluded_beyond_quality_range", quality_range_excluded_hits_},
          {"full_range_diagnostic", {{"used_for_readiness", false},
              {"support", full_scan_quality_.support},
              {"median_m", full_scan_quality_.median_m}, {"p90_m", full_scan_quality_.p90_m}}},
          {"sufficient", map_quality_.sufficient}, {"retried_source_tf", retried},
          {"age_sim_sec", (now_ns - source) * 1e-9}, {"pending", pending_scans_.size()}});
    }
    prune_scans(now_ns);
    break;
  }
}

bool Controller::pose_at(int64_t source, PoseSample & pose) const
{
  if (source <= 0 || odometry_.empty()) {return false;}
  try {
    const auto transform = tf_.lookupTransform("map", "base_link", rclcpp::Time(source));
    if (!finite_quaternion(transform.transform.rotation)) {return false;}
    const nav_msgs::msg::Odometry * before = nullptr;
    const nav_msgs::msg::Odometry * after = nullptr;
    for (const auto & odom : odometry_) {
      const auto stamp = search_perception::stamp_ns(odom.header.stamp);
      if (stamp <= source) {before = &odom;}
      if (stamp >= source) {after = &odom; break;}
    }
    if (!before || !after ||
      source - search_perception::stamp_ns(before->header.stamp) > 150000000LL ||
      search_perception::stamp_ns(after->header.stamp) - source > 150000000LL)
    {
      return false;
    }
    const auto finite_twist = [](const nav_msgs::msg::Odometry & odom) {
        return std::isfinite(odom.twist.twist.linear.x) &&
               std::isfinite(odom.twist.twist.linear.y) &&
               std::isfinite(odom.twist.twist.angular.z);
      };
    if (!finite_twist(*before) || !finite_twist(*after)) {return false;}
    pose.x = transform.transform.translation.x;
    pose.y = transform.transform.translation.y;
    pose.yaw = tf2::getYaw(transform.transform.rotation);
    // A frame near a stopping boundary must not borrow one nearby stopped
    // velocity sample. Require bracketing odometry and take the larger speed.
    pose.linear_speed = std::max(
      std::hypot(before->twist.twist.linear.x, before->twist.twist.linear.y),
      std::hypot(after->twist.twist.linear.x, after->twist.twist.linear.y));
    pose.angular_speed = std::max(std::abs(before->twist.twist.angular.z),
      std::abs(after->twist.twist.angular.z));
    pose.source_ns = source;
    return finite_pose(pose);
  } catch (const tf2::TransformException &) {
    return false;
  }
}

bool Controller::current_pose(PoseSample & pose) const
{
  if (odometry_.empty()) {return false;}
  try {
    // Navigation/readiness may use the newest common fresh control sample.
    // Person localization and scan images ALWAYS keep their exact source time.
    const auto latest = tf_.lookupTransform("map", "base_link", tf2::TimePointZero);
    const auto source = std::min(search_perception::stamp_ns(latest.header.stamp),
      search_perception::stamp_ns(odometry_.back().header.stamp));
    const auto current = node_.now().nanoseconds();
    if (source <= 0 || source > current || current - source > 300000000LL) {return false;}
    return pose_at(source, pose);
  } catch (const tf2::TransformException &) {
    return false;
  }
}

bool Controller::ready(std::string & reason, bool permit_localization_wait)
{
  const auto now = node_.now().nanoseconds();
  if (now <= 0 || first_sim_ <= 0 || now - first_sim_ < 1000000000LL) {
    reason = "progressing_sim_clock"; return false;
  }
  if (!have_map_) {reason = "map"; return false;}
  const auto scan = assess_scan_quality(
    map_quality_.sufficient, map_quality_.support, quality_ns_, now,
    map_quality_.median_m, map_quality_.p90_m, quality_median_limit_, quality_p90_limit_);
  if (map_quality_.finite_hits == 0 || (scan.health != ScanHealth::Healthy &&
    !(permit_localization_wait && scan.health == ScanHealth::Recoverable)))
  {
    reason = "scan_map_localization_consistency"; return false;
  }
  const bool waiting_for_covariance = permit_localization_wait &&
    last_amcl_health_ == AmclHealth::Recoverable;
  if ((!have_amcl_ && !waiting_for_covariance) || now - amcl_ns_ > 60000000000LL ||
    amcl_ns_ > now + 100000000LL)
  {
    reason = "finite_fresh_amcl_and_covariance"; return false;
  }
  const auto health = sensors_();
  if (!health.camera_depth_contract) {
    reason = "registered_camera_depth_contract"; return false;
  }
  for (auto source : {health.rgb_ns, health.depth_ns, health.camera_ns, health.detector_ns}) {
    if (source <= 0 || now - source > 5000000000LL || source > now + 100000000LL) {
      reason = "live_rgb_depth_calibration_detector"; return false;
    }
  }
  if (odometry_.empty() ||
    search_perception::stamp_ns(odometry_.back().header.stamp) > now + 100000000LL ||
    now - search_perception::stamp_ns(odometry_.back().header.stamp) > 500000000LL)
  {
    reason = "odometry"; return false;
  }
  try {
    const auto map_odom = tf_.lookupTransform("map", "odom", rclcpp::Time(0));
    if (!finite_quaternion(map_odom.transform.rotation)) {
      reason = "invalid_map_odom"; return false;
    }
    const double x = map_odom.transform.translation.x, y = map_odom.transform.translation.y;
    const double yaw = tf2::getYaw(map_odom.transform.rotation);
    if (!std::isfinite(x) || !std::isfinite(y)) {reason = "invalid_map_odom"; return false;}
    double reference_x = 0, reference_y = 0;
    int64_t reference_ns = 0;
    if (!correction_reference(tf_, now, reference_x, reference_y, reference_ns)) {
      reason = "fresh_odometry_tf_for_epoch_check"; return false;
    }
    const auto correction = map_correction_delta(
      {last_map_odom_x_, last_map_odom_y_, last_map_odom_yaw_}, {x, y, yaw},
      reference_x, reference_y);
    if (have_map_odom_ && home_recorded_ &&
      (correction.translation_m > 0.5 || correction.yaw_rad > 0.35))
    {
      home_epoch_valid_ = false;
      event("localization_discontinuity", {{"previous", {last_map_odom_x_,
            last_map_odom_y_, last_map_odom_yaw_}}, {"current", {x, y, yaw}},
          {"translation_at_base_m", correction.translation_m},
          {"yaw_change_rad", correction.yaw_rad},
          {"odom_reference_xy", {reference_x, reference_y}},
          {"odom_reference_source_ns", reference_ns},
          {"quarantined_people", people_()}});
      quarantine_();
      reason = "localization_discontinuity"; return false;
    }
    last_map_odom_x_ = x; last_map_odom_y_ = y; last_map_odom_yaw_ = yaw;
    have_map_odom_ = true;
    PoseSample current;
    if (!current_pose(current) ||
      !tf_.canTransform("base_link", node_.get_parameter("optical_frame").as_string(),
      rclcpp::Time(0)))
    {
      reason = "current_and_image_time_tf"; return false;
    }
  } catch (const tf2::TransformException &) {
    reason = "tf_chain"; return false;
  }
  if (!navigate_client_->action_server_is_ready() || !spin_client_->action_server_is_ready() ||
    !parameter_client_->service_is_ready() || !get_parameter_client_->service_is_ready())
  {
    reason = "nav2_action_and_parameter_servers"; return false;
  }
  return true;
}

void Controller::navigate(const search_coverage::Waypoint & target, bool home)
{
  if (heading_feedback_.active()) {
    if (target.x != target_.x || target.y != target_.y || target.yaw != target_.yaw ||
      target.position_tolerance_m != target_.position_tolerance_m || home != returning_)
    {fail("heading_feedback_navigation_target_changed"); return;}
    const bool already_paused = heading_feedback_.paused_for_navigation();
    if (!heading_feedback_.pause_navigation(elapsed(created_))) {
      fail("heading_feedback_navigation_pause_budget_exhausted"); return;
    }
    if (!already_paused) {
      event("heading_feedback_budget_paused_for_navigation", {
          {"navigation_pause", heading_feedback_.navigation_pauses()},
          {"segments", heading_feedback_.segments()},
          {"remaining_heading_wall_sec", heading_feedback_.remaining(elapsed(created_))}});
    }
  }
  target_ = target;
  returning_ = home;
  if (home) {home_action_succeeded_ = false;}
  configuring_ = true;
  const auto generation = ++navigation_configuration_generation_;
  state(home ? "returning_home" : "traveling");
  if (original_parameters_.empty()) {
    auto get_request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    get_request->names = {"general_goal_checker.xy_goal_tolerance",
      "general_goal_checker.yaw_goal_tolerance", "general_goal_checker.stateful",
      "progress_checker.required_movement_radius",
      "FollowPath.GoalAngleCritic.threshold_to_consider",
      "FollowPath.PathAngleCritic.threshold_to_consider", "FollowPath.GoalAngleCritic.enabled"};
    get_parameter_client_->async_send_request(get_request,
      [this, generation](rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture future) {
        if (done_ || !configuring_ || generation != navigation_configuration_generation_) {return;}
        const auto response = future.get();
        if (response->values.size() != 7 ||
        response->values[0].type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
        response->values[1].type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
        response->values[2].type != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL ||
        response->values[3].type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
        response->values[4].type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
        response->values[5].type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
        response->values[6].type != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL)
        {
          fail("cannot_snapshot_nav2_goal_tolerances"); return;
        }
        const std::array<std::string, 7> names = {"general_goal_checker.xy_goal_tolerance",
          "general_goal_checker.yaw_goal_tolerance", "general_goal_checker.stateful",
          "progress_checker.required_movement_radius",
          "FollowPath.GoalAngleCritic.threshold_to_consider",
          "FollowPath.PathAngleCritic.threshold_to_consider", "FollowPath.GoalAngleCritic.enabled"};
        for (std::size_t i = 0; i < response->values.size(); ++i) {
          rcl_interfaces::msg::Parameter parameter;
          parameter.name = names[i];
          parameter.value = response->values[i];
          original_parameters_.push_back(parameter);
        }
        event("nav2_parameters_snapshotted", {
          {"xy_tolerance", response->values[0].double_value},
          {"yaw_tolerance", response->values[1].double_value},
          {"stateful", response->values[2].bool_value},
          {"progress_radius_m", response->values[3].double_value},
          {"goal_angle_activation_m", response->values[4].double_value},
          {"path_angle_deactivation_m", response->values[5].double_value},
          {"goal_angle_enabled", response->values[6].bool_value}, {"parameters_count", 7}});
        navigate(target_, returning_);
      });
    return;
  }
  const auto policy = navigation_goal_policy(target.position_tolerance_m, navigation_retry_);
  auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  request->parameters.push_back(rclcpp::Parameter(
    "general_goal_checker.xy_goal_tolerance", policy.xy_tolerance_m).
    to_parameter_msg());
  request->parameters.push_back(rclcpp::Parameter(
    "general_goal_checker.yaw_goal_tolerance", policy.yaw_tolerance_rad).to_parameter_msg());
  // This action reaches position. A separate MRTP Spin aligns the required
  // heading, with strict mission XY/yaw checks after both actions. Keep this
  // position goal unlatched and leave room for stationary AMCL updates.
  request->parameters.push_back(rclcpp::Parameter(
    "general_goal_checker.stateful", policy.stateful).to_parameter_msg());
  // The course's 0.5 m progress radius cannot recognize centimetre corrections.
  // Retain its time allowance and the independent action wall-time deadline.
  request->parameters.push_back(rclcpp::Parameter(
    "progress_checker.required_movement_radius", policy.progress_radius_m).to_parameter_msg());
  // MPPI's course default scores final yaw throughout the last 0.5 m. At a
  // tight lateral correction this can favor remaining pointed at the goal
  // heading over rotating to approach the goal. Match activation to this
  // action's inner XY goal, including the larger recorded-home goal.
  request->parameters.push_back(rclcpp::Parameter(
    "FollowPath.GoalAngleCritic.threshold_to_consider",
    policy.goal_angle_activation_m).to_parameter_msg());
  // The course also stops scoring heading-to-position inside 0.5 m. Moving
  // final-yaw activation inward alone left neither heading critic active in
  // that interval, leaving a lateral correction without direct heading guidance.
  // Hand off these two costs at one radius without changing their weights,
  // bearing-angle activation, collision checks or the outer mission gates.
  request->parameters.push_back(rclcpp::Parameter(
    "FollowPath.PathAngleCritic.threshold_to_consider",
    policy.path_angle_deactivation_m).to_parameter_msg());
  // This phase reaches position; final heading is aligned by MRTP Spin.
  // Keep the paired radii and all critic weights unchanged, and restore the
  // original enabled value (including an originally false value) on cleanup.
  request->parameters.push_back(rclcpp::Parameter(
    "FollowPath.GoalAngleCritic.enabled", policy.goal_angle_enabled).to_parameter_msg());
  event("nav2_goal_policy", {{"navigation_retry", navigation_retry_},
      {"xy_tolerance_m", policy.xy_tolerance_m},
      {"yaw_tolerance_rad", policy.yaw_tolerance_rad}, {"stateful", policy.stateful},
      {"progress_radius_m", policy.progress_radius_m},
      {"goal_angle_activation_m", policy.goal_angle_activation_m},
      {"path_angle_deactivation_m", policy.path_angle_deactivation_m},
      {"goal_angle_enabled", policy.goal_angle_enabled}, {"parameters_count", 7},
      {"target", pose_json(target)}});
  parameter_client_->async_send_request(request,
    [this, generation](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
      if (done_ || !configuring_ || generation != navigation_configuration_generation_) {return;}
      configuring_ = false;
      const auto response = future.get();
      if (response->results.size() != 7 ||
      !std::all_of(response->results.begin(), response->results.end(),
      [](const auto & r) {return r.successful;}))
      {
        fail("nav2_goal_tolerance_configuration_failed"); return;
      }
      launch_worker("navigate");
    });
}

void Controller::begin_heading_alignment()
{
  if (!heading_feedback_.active()) {
    const auto timeout = std::min(spin_timeout_, kMaximumHeadingPhaseWallSec);
    heading_feedback_.begin(elapsed(created_), timeout,
      static_cast<std::size_t>(max_attempts_), goal_timeout_ + 5.0);
    heading_segment_finished_ns_ = 0;
    event("heading_feedback_started", {{"target", pose_json(target_)},
        {"active_heading_wall_timeout_sec", timeout},
        {"overall_wall_limit_sec", heading_feedback_.overall_wall_limit()},
        {"maximum_segments", kMaximumHeadingSegments}});
  }
  resume_heading_budget("heading_phase_reentry");
  action_mode_ = "spin";
  state("turning");
}

void Controller::resume_heading_budget(const std::string & reason)
{
  if (!heading_feedback_.paused_for_navigation()) {return;}
  const bool resumed = heading_feedback_.resume_heading(elapsed(created_));
  event("heading_feedback_budget_resumed", {{"reason", reason}, {"resumed", resumed},
      {"navigation_pauses", heading_feedback_.navigation_pauses()},
      {"segments", heading_feedback_.segments()},
      {"remaining_heading_wall_sec", heading_feedback_.remaining(elapsed(created_))}});
}

void Controller::launch_worker(const std::string & mode, double angle)
{
  if (worker_pid_ > 0) {fail("competing_worker_prevented"); return;}
  action_mode_ = mode;
  worker_result_ = output_ + ".action-" + std::to_string(action_records_.size()) +
    "-" + std::to_string(attempts_) + ".json";
  std::filesystem::remove(worker_result_);
  std::vector<std::string> args = {worker_path_, "--ros-args", "-p", "use_sim_time:=true",
    "-p", "mode:=" + mode, "-p", "output_path:=" + worker_result_,
    "-p", "x:=" + std::to_string(target_.x), "-p", "y:=" + std::to_string(target_.y),
    "-p", "yaw:=" + std::to_string(target_.yaw), "-p", "angle:=" + std::to_string(angle)};
  std::vector<char *> arguments;
  for (auto & arg : args) {
    arguments.push_back(arg.data());
  }
  arguments.push_back(nullptr);
  worker_pid_ = fork();
  if (worker_pid_ == 0) {
    setpgid(0, 0);
    prctl(PR_SET_PDEATHSIG, SIGKILL);
    if (getppid() == 1) {_exit(125);}
    // Fast DDS descriptors are not close-on-exec in this environment. A worker
    // must create its own ROS transport, without retaining the parent's ports
    // and shared-memory handles. Keep only its inherited standard streams.
    if (!close_inherited_descriptors()) {_exit(126);}
    execv(worker_path_.c_str(), arguments.data());
    _exit(127);
  }
  if (worker_pid_ < 0) {fail("cannot_start_navigator_worker"); return;}
  setpgid(worker_pid_, worker_pid_);
  action_wall_ = Steady::now();
  event("action_started", {{"action", mode}, {"target", pose_json(target_)},
      {"angle", angle}, {"attempt", attempts_ + 1}, {"worker_pid", worker_pid_}});
}

void Controller::poll_worker()
{
  int status = 0;
  const auto result = waitpid(worker_pid_, &status, WNOHANG);
  if (result == 0) {
    const double limit = action_mode_ == "spin" ? spin_timeout_ : goal_timeout_;
    Json progress = Json::object();
    try {
      std::ifstream progress_file(worker_result_);
      if (progress_file) {progress_file >> progress;}
    } catch (const Json::exception &) {
    }
    const bool accepted = progress.is_object() && progress.contains("accepted") &&
      progress["accepted"].is_boolean() && progress["accepted"].get<bool>();
    if (!accepted && elapsed(action_wall_) > std::min(15.0, limit)) {
      event("action_acceptance_timeout", {{"action", action_mode_},
          {"wall_limit_sec", std::min(15.0, limit)}, {"last_worker_stage", progress}});
      stop_actions();
      action_finished("timeout");
      return;
    }
    if (elapsed(action_wall_) > limit) {
      event("action_timeout", {{"action", action_mode_}, {"wall_limit_sec", limit}});
      stop_actions();
      action_finished("timeout");
    }
    return;
  }
  worker_pid_ = -1;
  Json evidence = Json::object();
  std::ifstream file(worker_result_);
  try {
    if (file) {file >> evidence;}
    if (!evidence.is_object()) {evidence = {{"status", "malformed_worker_result"}};}
  } catch (const Json::exception & error) {
    evidence = {{"status", "malformed_worker_result"}, {"reason", error.what()}};
  }
  std::string outcome = evidence.contains("status") && evidence["status"].is_string() ?
    evidence["status"].get<std::string>() : "malformed_worker_result";
  if (outcome == "starting" || outcome == "running" || outcome == "awaiting_goal_response") {
    outcome = "worker_error";
  }
  if (result < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    if (outcome == "success") {outcome = "worker_exit_error";}
  }
  event("action_result", {{"action", action_mode_}, {"result", evidence},
      {"exit_status", status}, {"path", worker_result_}});
  action_finished(outcome);
}

void Controller::action_finished(const std::string & outcome)
{
  // Spin failures and localization retries do not relax a fresh Navigate.
  // Reset after Navigate succeeds, so a later drift correction starts with
  // the original inner margin and must still earn fresh image-time credit.
  if (action_mode_ == "navigate") {navigation_retry_ = outcome != "success";}
  if (action_mode_ == "navigate") {resume_heading_budget("navigate_terminal_" + outcome);}
  if (action_mode_ == "spin") {
    // Failed/partial segments also require a new stopped control source before
    // a retry. A terminal result never licenses reuse of a pre-segment pose.
    heading_segment_finished_ns_ = node_.now().nanoseconds();
    stop_publisher_->publish(geometry_msgs::msg::Twist());
  }
  action_records_.push_back({{"action", action_mode_}, {"outcome", outcome},
      {"waypoint", waypoint_ + 1}, {"heading", heading_}, {"target", pose_json(target_)},
      {"wall_sec", elapsed(action_wall_)}});
  if (outcome != "success") {
    if (outcome != "timeout") {stop_actions();}
    ++attempts_;
    if (outcome == "canceled" || attempts_ >= max_attempts_) {
      fail("action_" + action_mode_ + "_" + outcome); return;
    }
    state("recovery");
    return;
  }
  if (returning_ && action_mode_ == "navigate") {home_action_succeeded_ = true;}
  if (action_mode_ == "spin") {
    state("turning");
  } else {
    state("arrival_verification");
  }
}

void Controller::begin_view()
{
  heading_feedback_.clear();
  view_pose_bad_ = false;
  view_pose_records_ = Json::array();
  const double yaw = search_coverage::wrap_angle(
    route_[waypoint_].yaw + search_coverage::kScanOffsetsRad[heading_]);
  target_ = route_[waypoint_];
  target_.yaw = yaw;
  view_.begin({target_.x, target_.y, yaw, target_.position_tolerance_m},
    node_.now().nanoseconds());
  state("settling");
}

void Controller::processed_image(int64_t source_ns)
{
  if (!enabled_ || !accepts_observation(source_ns)) {return;}
  const auto now = node_.now().nanoseconds();
  latency_.push_back({{"source_ns", source_ns}, {"arrival_ns", now},
      {"age_sim_sec", (now - source_ns) * 1e-9}, {"state", state_}});
  if (state_ != "settling" && state_ != "collecting_views") {return;}
  PoseSample captured;
  if (!pose_at(source_ns, captured)) {
    event("view_image_rejected", {{"source_ns", source_ns}, {"reason", "image_time_base_or_odom"}});
    return;
  }
  if (view_.observe(source_ns, captured, now)) {
    Json record = {{"source_ns", source_ns}, {"x", captured.x},
      {"y", captured.y}, {"yaw", captured.yaw}, {"linear_speed", captured.linear_speed},
      {"angular_speed", captured.angular_speed}};
    // Supplement the existing scan proof with full source-time poses so an
    // offline 3D coverage audit can check height/tilt for every credited image.
    // Missing metadata is explicit and cannot certify a 3D coverage domain.
    try {
      const auto base = tf_.lookupTransform("map", "base_link", rclcpp::Time(source_ns));
      const auto optical = tf_.lookupTransform("map",
        node_.get_parameter("optical_frame").as_string(), rclcpp::Time(source_ns));
      const auto full_pose = [](const geometry_msgs::msg::TransformStamped & transform) {
          const auto & p = transform.transform.translation;
          const auto & q = transform.transform.rotation;
          return Json{{"translation", {p.x, p.y, p.z}},
          {"rotation_xyzw", {q.x, q.y, q.z, q.w}}};
        };
      record["base_transform_at_image"] = full_pose(base);
      record["optical_transform_at_image"] = full_pose(optical);
      record["source_time_3d_tf_available"] = true;
    } catch (const tf2::TransformException & error) {
      record["source_time_3d_tf_available"] = false;
      record["source_time_3d_tf_error"] = error.what();
    }
    view_pose_records_.push_back(std::move(record));
    last_view_source_ = source_ns;
    event("processed_image", {{"source_ns", source_ns}, {"waypoint", waypoint_ + 1},
        {"heading", heading_}, {"captured_pose", {captured.x, captured.y, captured.yaw}},
        {"linear_speed", captured.linear_speed}, {"angular_speed", captured.angular_speed}});
  } else if (view_.images() == 0) {
    view_pose_records_ = Json::array();
  }
}

void Controller::tick()
{
  const auto sim = node_.now().nanoseconds();
  if (done_) {
    cleanup_tick();
    return;
  }
  if (sim > last_sim_) {
    clock_wall_ = Steady::now();
    if (first_sim_ <= 0) {first_sim_ = sim;}
  } else if (sim < last_sim_ && home_recorded_) {
    home_epoch_valid_ = false;
    event("clock_rewind", {{"quarantined_people", people_()}});
    quarantine_();
    fail("simulation_clock_rewind"); return;
  }
  last_sim_ = sim;
  if (nominal_update_future_.valid() &&
    nominal_update_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    (void)nominal_update_future_.get();
    nominal_update_future_ = {};
  }
  if (!localization_recovering_ && !nominal_update_future_.valid() &&
    elapsed(localization_request_wall_) > 10.0 &&
    localization_update_client_->service_is_ready())
  {
    // A stationary AMCL need not republish its pose without an update.
    // This requests ordinary scan/map localization; it supplies no pose.
    localization_request_wall_ = Steady::now();
    auto pending = localization_update_client_->async_send_request(
      std::make_shared<std_srvs::srv::Empty::Request>());
    nominal_update_future_ = pending.future.share();
  }
  if (home_recorded_ && elapsed(clock_wall_) > clock_timeout_) {
    fail("simulation_clock_stalled"); return;
  }
  // One active-heading budget includes segment startup, stopping, retries
  // and localization waits. Only corrective Navigate setup/worker time is
  // excluded; an overall bound remains active even during that pause.
  if (heading_feedback_.expired(elapsed(created_))) {
    fail("heading_feedback_wall_timeout"); return;
  }
  process_scans(sim);
  if (localization_recovering_) {
    localization_recovery_tick(sim);
    return;
  }
  std::string not_ready;
  if (!ready(not_ready)) {
    view_pose_bad_ = false;
    if (home_recorded_ && !done_ && not_ready == "scan_map_localization_consistency") {
      const auto scan = assess_scan_quality(
        map_quality_.sufficient, map_quality_.support, quality_ns_, sim,
        map_quality_.median_m, map_quality_.p90_m, quality_median_limit_, quality_p90_limit_);
      if (scan.health == ScanHealth::Recoverable) {
        begin_localization_recovery(quality_ns_, "scan_map_residual_" + scan.reason);
        return;
      }
    }
    if (elapsed(waiting_log_wall_) > 5.0) {
      waiting_log_wall_ = Steady::now();
      event("readiness_wait", {{"reason", not_ready}});
    }
    if (home_recorded_) {
      view_.invalidate(not_ready);
      if (!health_bad_) {health_bad_ = true; health_bad_wall_ = Steady::now();}
      if (not_ready == "localization_discontinuity" || elapsed(health_bad_wall_) >= 0.5) {
        fail(not_ready);
      }
      return;
    }
    if (elapsed(created_) > startup_timeout_) {fail("readiness_timeout_" + not_ready);}
    return;
  }
  health_bad_ = false;
  PoseSample current;
  if (!current_pose(current)) {view_pose_bad_ = false; return;}
  if (state_ == "startup") {
    if (std::abs(current.linear_speed) > 0.02 || std::abs(current.angular_speed) > 0.03) {return;}
    state("recording_home");
    home_ = {current.x, current.y, current.yaw, return_xy_};
    home_recorded_ = true;
    mission_sim_ = sim;
    observation_fence_.start(sim);
    event("home_recorded", {{"home", pose_json(home_)}, {"pose_source_ns", current.source_ns},
        {"amcl", {
            {"x", amcl_.pose.pose.position.x}, {"y", amcl_.pose.pose.position.y},
            {"covariance", amcl_.pose.covariance}}}});
    attempts_ = 0;
    navigate(route_.front(), false);
    return;
  }
  if (configuring_) {
    if (elapsed(state_wall_) > 5.0) {fail("nav2_parameter_service_timeout");}
    return;
  }
  if (worker_pid_ > 0) {poll_worker(); return;}
  if (state_ == "recovery") {
    stop_publisher_->publish(geometry_msgs::msg::Twist());
    if (!cancellations_complete() || !stopped() || retiring_pid_ > 0) {
      if (retiring_pid_ > 0 && waitpid(retiring_pid_, nullptr, WNOHANG) == retiring_pid_) {
        retiring_pid_ = -1;
      }
      if (elapsed(state_wall_) > 5.0) {fail("recovery_cancellation_or_stop_unverified");}
      return;
    }
    if (elapsed(state_wall_) >= 1.0) {
      if (action_mode_ == "navigate") {navigate(target_, returning_);} else {
        begin_heading_alignment();
      }
    }
    return;
  }
  if (state_ == "turning") {
    stop_publisher_->publish(geometry_msgs::msg::Twist());
    if (!cancellations_complete() || retiring_pid_ > 0 || !stopped()) {
      if (retiring_pid_ > 0 && waitpid(retiring_pid_, nullptr, WNOHANG) == retiring_pid_) {
        retiring_pid_ = -1;
      }
      if (elapsed(state_wall_) > 5.0) {fail("heading_feedback_stop_or_cancel_unverified");}
      return;
    }
    // Never reuse a control pose from before the completed segment. Freshness
    // and all scan/AMCL/TF health guards were checked above as usual.
    if (current.source_ns < heading_segment_finished_ns_) {return;}
    const double xy = std::hypot(current.x - target_.x, current.y - target_.y);
    const double yaw = angle_error(current.yaw, target_.yaw);
    const double yaw_limit = returning_ ? return_yaw_ :
      search_coverage::kMaximumHeadingErrorRad;
    if (xy > target_.position_tolerance_m) {
      // Position corrections retain the existing shared retry budget. Neither
      // a partial Spin nor feedback alone earns an arrival or a view.
      state("arrival_verification");
      return;
    }
    if (yaw <= yaw_limit) {
      event("heading_feedback_aligned", {{"segments", heading_feedback_.segments()},
          {"current_yaw", current.yaw}, {"yaw_error_rad", yaw},
          {"xy_error_m", xy}, {"pose_source_ns", current.source_ns},
          {"remaining_wall_sec", heading_feedback_.remaining(elapsed(created_))}});
      state("arrival_verification");
      return;
    }
    const auto segment = heading_feedback_.next(elapsed(created_), target_.yaw, current.yaw);
    if (!segment) {fail("heading_feedback_segment_budget_exhausted"); return;}
    event("heading_feedback_segment", {{"segment", heading_feedback_.segments()},
        {"angle", *segment}, {"current_yaw", current.yaw}, {"target_yaw", target_.yaw},
        {"yaw_error_rad", yaw}, {"xy_error_m", xy},
        {"pose_source_ns", current.source_ns},
        {"remaining_wall_sec", heading_feedback_.remaining(elapsed(created_))}});
    launch_worker("spin", *segment);
    return;
  }
  if (state_ == "arrival_verification") {
    const double xy = std::hypot(current.x - target_.x, current.y - target_.y);
    const double yaw = angle_error(current.yaw, target_.yaw);
    const double yaw_limit = returning_ ? return_yaw_ :
      search_coverage::kMaximumHeadingErrorRad;
    if (action_mode_ == "spin" && heading_feedback_.active() &&
      xy <= target_.position_tolerance_m && yaw > yaw_limit)
    {
      // A fresh correction between segment verification and arrival still
      // belongs to this bounded phase, without charging an action retry.
      begin_heading_alignment();
      return;
    }
    if (action_mode_ == "navigate" && xy <= target_.position_tolerance_m && yaw > yaw_limit) {
      // Navigation's position-only goal is not a completed view/home return.
      // Stop first, then use the collision-checked MRTP Spin for final heading.
      // This is the expected second phase, so it consumes no retry by itself.
      stop_publisher_->publish(geometry_msgs::msg::Twist());
      if (!stopped()) {
        if (elapsed(state_wall_) > 5.0) {fail("robot_not_stopped_after_position_action");}
        return;
      }
      event("position_arrived_begin_heading_alignment", {{"xy_error_m", xy},
          {"yaw_error_rad", yaw}, {"required_yaw_tolerance_rad", yaw_limit},
          {"target", pose_json(target_)}, {"returning_home", returning_}});
      begin_heading_alignment();
      return;
    }
    if (xy > target_.position_tolerance_m ||
      yaw > yaw_limit)
    {
      if (elapsed(state_wall_) < 1.0) {return;}
      event("arrival_gate_failed", {{"xy_error_m", xy}, {"yaw_error_rad", yaw},
          {"target", pose_json(target_)}});
      ++attempts_;
      if (attempts_ >= max_attempts_) {fail("achieved_pose_gate_failed"); return;}
      if (xy > target_.position_tolerance_m || returning_) {navigate(target_, returning_);} else {
        begin_heading_alignment();
      }
      return;
    }
    if (std::abs(current.linear_speed) > 0.02 || std::abs(current.angular_speed) > 0.03) {
      if (elapsed(state_wall_) > 5.0) {fail("robot_not_stopped_after_action");}
      return;
    }
    event("arrival_verified", {{"xy_error_m", xy}, {"yaw_error_rad", yaw},
        {"actual", {current.x, current.y, current.yaw}}, {"returning_home", returning_}});
    if (returning_) {
      home_xy_error_ = xy; home_yaw_error_ = yaw;
      const CompletionEvidence evidence{route_.size() * 8, views_completed_,
        home_recorded_, home_epoch_valid_, home_action_succeeded_, xy, yaw,
        return_xy_, return_yaw_, current.linear_speed, current.angular_speed};
      std::string reason;
      if (!can_complete(evidence, &reason)) {
        fail("completion_guard_" + reason); return;
      }
      heading_feedback_.clear();
      frozen_ = true;
      state("finalizing");
      finalize("completed", "all_required_views_and_home_verified");
    } else {begin_view();}
    return;
  }
  if (state_ == "settling" || state_ == "collecting_views") {
    const auto previous_settle = view_.settled_after_ns();
    view_.update(sim, current);
    if (view_.images() == 0) {view_pose_records_ = Json::array();}
    if (previous_settle > 0 && view_.settled_after_ns() == 0) {
      event("view_reset", {{"reason", view_.last_reason()}});
    }
    const double xy = std::hypot(current.x - target_.x, current.y - target_.y);
    const double yaw = angle_error(current.yaw, target_.yaw);
    const bool xy_bad = xy > target_.position_tolerance_m;
    const bool yaw_bad = yaw > search_coverage::kMaximumHeadingErrorRad;
    if ((xy_bad || yaw_bad) && stopped()) {
      if (!view_pose_bad_) {
        view_pose_bad_ = true;
        view_pose_bad_wall_ = Steady::now();
      }
      if (elapsed(view_pose_bad_wall_) >= 1.0) {
        view_pose_bad_ = false;
        view_.invalidate("correcting_current_pose_gate");
        view_pose_records_ = Json::array();
        ++attempts_;
        event("view_pose_correction", {{"xy_error_m", xy}, {"yaw_error_rad", yaw},
            {"current_pose_source_ns", current.source_ns}, {"attempts_consumed", attempts_},
            {"maximum_attempts", max_attempts_}, {"target", pose_json(target_)},
            {"action", xy_bad ? "navigate" : "spin"}});
        if (attempts_ >= max_attempts_) {fail("view_pose_correction_attempts_exhausted"); return;}
        // Keep the target and heading, then require a completely new view after
        // actual action/arrival success. Arrival never replenishes this budget;
        // only completing the view does. Strict readiness/current_pose above
        // prevent steering from stale images or uncertain localization.
        if (xy_bad) {navigate(target_, false);} else {
          begin_heading_alignment();
        }
        return;
      }
    } else {view_pose_bad_ = false;}
    if (view_.settled_after_ns() > 0 && sim > view_.settled_after_ns() &&
      state_ == "settling")
    {
      // Keep one timeout for the entire view, including all reset intervals.
      state_ = "collecting_views";
      event("state", {{"waypoint", waypoint_ + 1}, {"heading", heading_}});
    }
    if (view_.complete(sim)) {
      Json proof = {{"waypoint", waypoint_ + 1}, {"heading", heading_},
        {"target", pose_json(target_)}, {"stationary_since_ns", view_.stationary_since_ns()},
        {"settled_after_ns", view_.settled_after_ns()}, {"completed_ns", sim},
        {"stationary_through_ns", view_.stationary_through_ns()},
        {"source_stamps", view_.source_stamps()}, {"image_poses", view_pose_records_}};
      view_records_.push_back(proof);
      ++views_completed_;
      event("view_completed", proof);
      attempts_ = 0;
      localization_recoveries_for_work_ = 0;
      if (++heading_ < search_coverage::kScanOffsetsRad.size()) {
        target_.yaw = search_coverage::wrap_angle(
          route_[waypoint_].yaw + search_coverage::kScanOffsetsRad[heading_]);
        begin_heading_alignment();
      } else {
        heading_ = 0;
        if (++waypoint_ < route_.size()) {navigate(route_[waypoint_], false);} else {
          drain_start_ = sim; state("draining_delayed_observations");
        }
      }
      return;
    }
    if (elapsed(state_wall_) > view_timeout_) {
      missed_.push_back({{"waypoint", waypoint_ + 1}, {"heading", heading_},
          {"reason", view_.last_reason()}, {"images", view_.images()}});
      fail("view_evidence_timeout_" + view_.last_reason());
    }
    return;
  }
  if (state_ == "draining_delayed_observations" && (sim - drain_start_) * 1e-9 >= drain_sec_) {
    // All image timestamps after this cutoff are excluded from the final list.
    frozen_ = true;
    event("perception_frozen", {{"last_eligible_source_ns", sim}, {"people", people_()}});
    navigate(home_, true);
  }
}

void Controller::stop_actions()
{
  // Includes parameter failure/timeout, cancellation and localization pause:
  // no navigation exclusion leaks into stopping or a recovery interval.
  resume_heading_budget("stop_or_cancel");
  ++navigation_configuration_generation_;
  configuring_ = false;
  if (rclcpp::ok()) {
    if (navigate_client_ && navigate_client_->action_server_is_ready()) {
      cancel_nav_ = navigate_client_->async_cancel_all_goals();
    }
    if (spin_client_ && spin_client_->action_server_is_ready()) {
      cancel_spin_ = spin_client_->async_cancel_all_goals();
    }
    if (stop_publisher_) {stop_publisher_->publish(geometry_msgs::msg::Twist());}
  }
  if (worker_pid_ > 0) {
    // SIGKILL is intentional: MRTP's shutdown destructor can itself wait
    // forever. Nav2 cancellation is independently dispatched above.
    kill(-worker_pid_, SIGKILL);
    if (waitpid(worker_pid_, nullptr, WNOHANG) == 0) {retiring_pid_ = worker_pid_;}
    worker_pid_ = -1;
  }
}

bool Controller::cancellations_complete() const
{
  for (const auto & future : {cancel_nav_, cancel_spin_}) {
    if (future.valid() && future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return false;
    }
    if (future.valid()) {
      const auto response = future.get();
      if (!response ||
        response->return_code != action_msgs::srv::CancelGoal::Response::ERROR_NONE)
      {
        return false;
      }
    }
  }
  return true;
}

bool Controller::stopped() const
{
  const auto now = node_.now().nanoseconds();
  return !odometry_.empty() &&
         search_perception::stamp_ns(odometry_.back().header.stamp) <= now &&
         now - search_perception::stamp_ns(
    odometry_.back().header.stamp) <= 500000000LL &&
         std::hypot(odometry_.back().twist.twist.linear.x,
      odometry_.back().twist.twist.linear.y) <= 0.02 &&
         std::abs(odometry_.back().twist.twist.angular.z) <= 0.03;
}

void Controller::cleanup_tick()
{
  stop_publisher_->publish(geometry_msgs::msg::Twist());
  if (retiring_pid_ > 0) {
    const auto reaped = waitpid(retiring_pid_, nullptr, WNOHANG);
    if (reaped == retiring_pid_ || reaped < 0) {retiring_pid_ = -1;}
  }
  if (!restore_requested_) {
    restore_requested_ = true;
    if (original_parameters_.empty()) {
      restore_acknowledged_ = true;
    } else if (parameter_client_->service_is_ready()) {
      auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
      request->parameters = original_parameters_;
      parameter_client_->async_send_request(request,
        [this](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
          const auto response = future.get();
          restore_acknowledged_ = original_parameters_.size() == 7 &&
          response->results.size() == 7 &&
          std::all_of(response->results.begin(), response->results.end(),
          [](const auto & r) {return r.successful;});
          event("nav2_parameters_restored", {{"success", restore_acknowledged_},
            {"parameters_count", original_parameters_.size()},
            {"goal_angle_enabled", original_parameters_.at(6).value.bool_value}});
        });
    }
  }
  if (result_written_) {return;}
  const bool clean = cancellations_complete() && retiring_pid_ <= 0 &&
    restore_acknowledged_ && stopped();
  if (elapsed(done_wall_) >= 2.0 && (clean || elapsed(done_wall_) >= 5.0)) {
    if (!clean && final_status_ == "completed") {
      final_status_ = "failed";
      final_reason_ = "final_cleanup_unverified";
    }
    state(final_status_);
    write_result(final_status_, final_reason_);
    result_written_ = true;
  }
}

void Controller::epoch_invalidated(const std::string & reason)
{
  if (!enabled_ || !home_recorded_ || result_written_) {return;}
  home_epoch_valid_ = false;
  event("epoch_invalidated", {{"reason", reason}, {"quarantined_people", people_()}});
  if (done_) {
    if (final_status_ == "completed") {
      final_status_ = "failed";
      final_reason_ = "epoch_invalidated_" + reason;
    }
    return;
  }
  fail("epoch_invalidated_" + reason);
}

bool Controller::epoch_consistent()
{
  if (!enabled_ || !home_recorded_) {return true;}
  if (!home_epoch_valid_) {return false;}
  try {
    const auto transform = tf_.lookupTransform("map", "odom", rclcpp::Time(0));
    const auto & p = transform.transform.translation;
    double reference_x = 0, reference_y = 0;
    int64_t reference_ns = 0;
    if (!correction_reference(tf_, node_.now().nanoseconds(),
      reference_x, reference_y, reference_ns))
    {
      // The readiness watchdog bounds unavailable current input. Do not call
      // an unobserved correction a discontinuity or reset compatible tracks.
      return true;
    }
    const auto correction = map_correction_delta(
      {last_map_odom_x_, last_map_odom_y_, last_map_odom_yaw_},
      {p.x, p.y, tf2::getYaw(transform.transform.rotation)}, reference_x, reference_y);
    if (have_map_odom_ &&
      (correction.translation_m > 0.5 || correction.yaw_rad > 0.35))
    {
      event("localization_discontinuity", {{"context", "before_observation"},
          {"previous", {last_map_odom_x_, last_map_odom_y_, last_map_odom_yaw_}},
          {"current", {p.x, p.y, tf2::getYaw(transform.transform.rotation)}},
          {"translation_at_base_m", correction.translation_m},
          {"yaw_change_rad", correction.yaw_rad},
          {"odom_reference_xy", {reference_x, reference_y}},
          {"odom_reference_source_ns", reference_ns}});
      epoch_invalidated("map_odom_discontinuity_before_observation");
      return false;
    }
  } catch (const tf2::TransformException &) {
    // Missing historical inputs remain retried by the perception queue; the
    // separate readiness/health watchdog bounds loss of the current chain.
  }
  return true;
}

void Controller::fail(const std::string & reason)
{
  if (done_) {return;}
  failure_ = reason;
  view_.invalidate(reason);
  stop_actions();
  frozen_ = true;
  finalize("failed", reason);
}

void Controller::cancel(const std::string & reason)
{
  if (!enabled_ || done_) {return;}
  stop_actions();
  frozen_ = true;
  finalize("cancelled", reason);
}

void Controller::finalize(const std::string & status, const std::string & reason)
{
  observation_fence_.pause();
  if (localization_recovering_) {
    auto & record = localization_recovery_records_.back();
    record["outcome"] = status;
    record["reason"] = reason;
    record["ended_sim_ns"] = node_.now().nanoseconds();
    record["ended_wall_sec"] = elapsed(created_);
    record["healthy_sources"] = localization_window_.healthy_count();
    record["nomotion_requests"] = localization_window_.request_count();
    event("localization_recovery_ended", record);
    localization_recovering_ = false;
    localization_stopped_ready_ = false;
  }
  done_ = true;
  done_wall_ = Steady::now();
  final_status_ = status;
  final_reason_ = reason;
  state("finalizing");
}

void Controller::write_result(const std::string & status, const std::string & reason)
{
  const auto sim = node_.now().nanoseconds();
  Json uncompleted = Json::array();
  for (std::size_t waypoint = 1; waypoint <= route_.size(); ++waypoint) {
    for (std::size_t heading = 0; heading < 8; ++heading) {
      const auto completed = std::find_if(view_records_.begin(), view_records_.end(),
          [waypoint, heading](const auto & view) {
            return view["waypoint"] == waypoint && view["heading"] == heading;
        });
      if (completed == view_records_.end()) {
        uncompleted.push_back({{"waypoint", waypoint}, {"heading", heading},
            {"reason", reason}, {"status", "not_completed"}});
      }
    }
  }
  Json result = {{"schema_version", 1}, {"status", status}, {"reason", reason},
    {"mode", mode_}, {"source_identity", source_identity_},
    {"home_recorded", home_recorded_}, {"home_epoch_valid", home_epoch_valid_},
    {"home_navigation_action_succeeded", home_action_succeeded_},
    {"home", pose_json(home_)}, {"home_xy_tolerance_m", return_xy_},
    {"home_yaw_tolerance_rad", return_yaw_}, {"stopped", stopped()},
    {"cleanup", {{"cancellation_responses_received", cancellations_complete()},
        {"worker_reaped", retiring_pid_ <= 0 && worker_pid_ <= 0},
        {"nav2_parameters_restored", restore_acknowledged_}}},
    {"localization_quality", {{"source_ns", quality_ns_}, {"support", map_quality_.support},
        {"median_m", map_quality_.median_m}, {"p90_m", map_quality_.p90_m},
        {"max_median_m", quality_median_limit_}, {"max_p90_m", quality_p90_limit_},
        {"quality_range_m", quality_range_m_}, {"sensor_range_max_m", sensor_range_max_m_},
        {"excluded_beyond_quality_range", quality_range_excluded_hits_},
        {"full_range_diagnostic", {{"used_for_readiness", false},
            {"support", full_scan_quality_.support}, {"median_m", full_scan_quality_.median_m},
            {"p90_m", full_scan_quality_.p90_m}}}}},
    {"localization_recovery", {{"count", localization_recoveries_total_},
        {"records", localization_recovery_records_},
        {"observation_cutoff_source_ns", observation_fence_.cutoff_ns()},
        {"observations_paused", observation_fence_.paused()},
        {"strict_max_xy_variance", covariance_xy_},
        {"strict_max_yaw_variance", covariance_yaw_}}},
    {"scan_processing", {{"received", scans_received_}, {"processed", scans_processed_},
        {"pending", pending_scans_.size()}, {"pending_peak", scan_pending_peak_},
        {"maximum_pending", kMaximumPendingScans}, {"history_sim_sec", 2.0},
        {"quality_interval_sim_sec", 0.5}, {"exact_source_tf", true},
        {"newest_received_source_ns", newest_scan_source_ns_},
        {"tf_wait_attempts", scan_tf_wait_attempts_},
        {"scans_waited_for_tf", scans_waited_for_tf_},
        {"scans_recovered_after_tf_wait", scans_recovered_after_tf_wait_},
        {"rejections", scan_rejections_}}},
    {"return", {{"xy_error", home_xy_error_}, {"yaw_error", home_yaw_error_},
        {"action_result", status == "completed" ? "success" : "unverified"}}},
    {"waypoints_required", route_.size()}, {"views_required", route_.size() * 8},
    {"views_completed", views_completed_}, {"views", view_records_},
    {"missed_views", uncompleted}, {"view_timeout_details", missed_},
    {"actions", action_records_}, {"people", people_()}, {"processing", latency_},
    {"start_sim_ns", mission_sim_}, {"end_sim_ns", sim},
    {"sim_duration", mission_sim_ > 0 ? (sim - mission_sim_) * 1e-9 : 0.0},
    {"wall_duration", elapsed(created_)}, {"events_path", events_path_}};
  std::ofstream file(output_ + ".tmp");
  file << result.dump(2) << '\n';
  file.close();
  if (!file) {throw std::runtime_error("Cannot export final mission result");}
  std::filesystem::rename(output_ + ".tmp", output_);
  std_msgs::msg::String message; message.data = result.dump();
  result_publisher_->publish(message);
  RCLCPP_INFO(node_.get_logger(), "Mission result %s: %s; %zu/%zu views, %s",
    status.c_str(), reason.c_str(), views_completed_, route_.size() * 8, output_.c_str());
  for (const auto & person : result["people"]) {
    RCLCPP_INFO(node_.get_logger(), "Final confirmed person: %s", person.dump().c_str());
  }
}

bool Controller::finished() const
{
  return enabled_ && done_ && result_written_;
}
int Controller::exit_code() const
{
  return state_ == "completed" ? 0 : 1;
}
}  // namespace search_mission
