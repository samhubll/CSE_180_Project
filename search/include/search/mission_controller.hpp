// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__MISSION_CONTROLLER_HPP_
#define SEARCH__MISSION_CONTROLLER_HPP_

#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nlohmann/json.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "search/coverage_plan.hpp"
#include "search/mission.hpp"
#include "search/heading_feedback.hpp"
#include "search/localization_quality.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_ros/buffer.hpp"

namespace search_mission
{
struct SensorHealth
{
  int64_t rgb_ns = 0;
  int64_t depth_ns = 0;
  int64_t camera_ns = 0;
  int64_t detector_ns = 0;
  bool camera_depth_contract = false;
};

// Called exclusively by the perception executor. MRTP's spinning/blocking API
// lives in a supervised child process; this object never blocks that executor.
class Controller
{
public:
  Controller(
    rclcpp::Node & node, tf2_ros::Buffer & tf,
    std::function<SensorHealth()> sensors, std::function<nlohmann::json()> people,
    std::function<void()> quarantine);
  ~Controller();
  void processed_image(int64_t source_ns);
  void cancel(const std::string & reason);
  void epoch_invalidated(const std::string & reason);
  bool epoch_consistent();
  bool finished() const;
  int exit_code() const;
  bool frozen() const {return frozen_;}
  bool enabled() const {return enabled_;}
  int64_t observation_start_ns() const {return mission_sim_;}
  bool accepts_observation(int64_t source_ns) const
  {
    return !enabled_ || (!done_ && !frozen_ && observation_fence_.accepts(source_ns));
  }

private:
  using Clock = std::chrono::steady_clock;
  void tick();
  void event(const std::string & name, nlohmann::json details = {});
  void state(const std::string & name);
  bool pose_at(int64_t source, PoseSample & pose) const;
  bool current_pose(PoseSample & pose) const;
  bool ready(std::string & reason, bool permit_localization_wait = false);
  void begin_localization_recovery(int64_t loss_source_ns, const std::string & trigger);
  void reset_localization_stability();
  void localization_recovery_tick(int64_t sim_ns);
  void resume_localization_recovery(int64_t sim_ns);
  void queue_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);
  void process_scans(int64_t now_ns);
  void prune_scans(int64_t now_ns);
  void navigate(const search_coverage::Waypoint & target, bool home);
  void begin_heading_alignment();
  void resume_heading_budget(const std::string & reason);
  void launch_worker(const std::string & mode, double angle = 0.0);
  void poll_worker();
  void action_finished(const std::string & outcome);
  void begin_view();
  void fail(const std::string & reason);
  void stop_actions();
  bool cancellations_complete() const;
  bool stopped() const;
  void cleanup_tick();
  void finalize(const std::string & status, const std::string & reason);
  void write_result(const std::string & status, const std::string & reason);
  void on_amcl(const geometry_msgs::msg::PoseWithCovarianceStamped & pose);

  rclcpp::Node & node_;
  tf2_ros::Buffer & tf_;
  std::function<SensorHealth()> sensors_;
  std::function<nlohmann::json()> people_;
  std::function<void()> quarantine_;
  std::string mode_, output_, events_path_, worker_path_, worker_result_, state_ = "startup";
  std::string failure_, action_mode_, amcl_topic_, source_identity_;
  std::string final_status_, final_reason_;
  std::vector<search_coverage::Waypoint> route_;
  search_coverage::Waypoint home_{}, target_{};
  std::size_t waypoint_ = 0, heading_ = 0, views_completed_ = 0;
  int attempts_ = 0, max_attempts_ = 2, worker_pid_ = -1;
  bool enabled_ = false, have_map_ = false, have_amcl_ = false, home_recorded_ = false;
  bool returning_ = false, configuring_ = false, frozen_ = false, done_ = false;
  bool home_epoch_valid_ = true, have_map_odom_ = false;
  bool home_action_succeeded_ = false;
  bool navigation_retry_ = false;
  bool localization_recovering_ = false;
  bool localization_stopped_ready_ = false;
  int64_t localization_healthy_source_floor_ns_ = 0;
  std::string localization_resume_state_, localization_resume_action_;
  std::size_t localization_recoveries_for_work_ = 0, localization_recoveries_total_ = 0;
  uint64_t navigation_configuration_generation_ = 0;
  int64_t newest_amcl_source_ns_ = 0;
  AmclHealth last_amcl_health_ = AmclHealth::Fatal;
  ObservationFence observation_fence_;
  RecoveryWindow localization_window_;
  HeadingFeedback heading_feedback_;
  int64_t heading_segment_finished_ns_ = 0;
  std::shared_future<std_srvs::srv::Empty::Response::SharedPtr> recovery_update_future_;
  std::shared_future<std_srvs::srv::Empty::Response::SharedPtr> nominal_update_future_;
  nlohmann::json localization_recovery_records_ = nlohmann::json::array();
  bool result_written_ = false, restore_requested_ = false, restore_acknowledged_ = false;
  int retiring_pid_ = -1;
  std::vector<rcl_interfaces::msg::Parameter> original_parameters_;
  std::shared_future<action_msgs::srv::CancelGoal::Response::SharedPtr> cancel_nav_, cancel_spin_;
  double return_xy_ = 0.25, return_yaw_ = 0.10;
  double startup_timeout_ = 90.0, goal_timeout_ = 240.0, spin_timeout_ = 45.0;
  double view_timeout_ = 20.0, clock_timeout_ = 3.0, covariance_xy_ = 0.25;
  double covariance_yaw_ = 0.12, drain_sec_ = 5.0;
  double last_map_odom_x_ = 0, last_map_odom_y_ = 0, last_map_odom_yaw_ = 0;
  double home_xy_error_ = -1, home_yaw_error_ = -1;
  int64_t first_sim_ = 0, last_sim_ = 0, mission_sim_ = 0, drain_start_ = 0;
  int64_t amcl_ns_ = 0, last_view_source_ = 0;
  Clock::time_point created_, state_wall_, clock_wall_, action_wall_, done_wall_;
  Clock::time_point localization_request_wall_, waiting_log_wall_;
  Clock::time_point health_bad_wall_, view_pose_bad_wall_;
  bool health_bad_ = false, view_pose_bad_ = false;
  std::unique_ptr<search_localization::DistanceField> map_distance_;
  search_localization::QualityMetrics map_quality_, full_scan_quality_;
  double quality_range_m_ = 8.0, sensor_range_max_m_ = 0;
  std::size_t quality_range_excluded_hits_ = 0;
  int64_t quality_ns_ = 0, last_quality_log_ns_ = 0;
  struct PendingScan
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr message;
    bool waiting_for_tf = false;
  };
  std::deque<PendingScan> pending_scans_;
  int64_t newest_scan_source_ns_ = 0, last_scan_wait_log_ns_ = 0;
  std::size_t scans_received_ = 0, scans_processed_ = 0, scan_pending_peak_ = 0;
  std::size_t scan_tf_wait_attempts_ = 0, scans_waited_for_tf_ = 0;
  std::size_t scans_recovered_after_tf_wait_ = 0;
  std::map<std::string, std::size_t> scan_rejections_;
  double quality_median_limit_ = 0.20, quality_p90_limit_ = 0.50;
  geometry_msgs::msg::PoseWithCovarianceStamped amcl_;
  std::deque<nav_msgs::msg::Odometry> odometry_;
  ViewEvidence view_;
  nlohmann::json view_records_ = nlohmann::json::array();
  nlohmann::json view_pose_records_ = nlohmann::json::array();
  nlohmann::json action_records_ = nlohmann::json::array();
  nlohmann::json missed_ = nlohmann::json::array();
  nlohmann::json latency_ = nlohmann::json::array();
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_, result_publisher_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigate_client_;
  rclcpp_action::Client<nav2_msgs::action::Spin>::SharedPtr spin_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr parameter_client_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr get_parameter_client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr localization_update_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace search_mission
#endif  // SEARCH__MISSION_CONTROLLER_HPP_
