// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Diagnostic copy of search/test/environment_probe.cpp, SHA256:
// 32aca8dc4af13489d3cfbe938a1db08eefb9b5e78dc06600aeb9e5fc9bcc9cb3.
// Prospective source-safety protocol v2; archived v1 retains old pass semantics.
// Safe availability rejection is reported separately from accepted-source safety.
// Read-only live evidence. No motion, model truth or latest-TF localization.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "search/perception.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
using search_perception::stamp_ns;
constexpr const char * kOptical = "oakd_rgb_camera_optical_frame";
constexpr int64_t kHistoryNs = 12000000000LL;
constexpr int64_t kDepthToleranceNs = 20000000LL;
constexpr int64_t kMaximumAgeNs = 5000000000LL;
constexpr size_t kMaximumRejectionRecords = 20000;

struct SourceEvidence
{
  int64_t source = 0, arrival = 0, decision = 0;
  int64_t depth_delta = std::numeric_limits<int64_t>::max();
  bool headers = true, rgb = false, calibration = false, odometry = false;
  bool historical_tf = false, finite_tf = false;
};

std::string source_problem(const SourceEvidence & e)
{
  if (!e.headers || e.source <= 0) {return "source_header_mismatch";}
  if (e.arrival - e.source < -100000000LL || e.arrival - e.source > kMaximumAgeNs ||
    e.decision - e.source < 0 || e.decision - e.source > kMaximumAgeNs)
  {return "stale_or_future_array";}
  if (!e.rgb) {return "rgb_header_missing";}
  if (e.depth_delta < -kDepthToleranceNs || e.depth_delta > kDepthToleranceNs) {
    return "depth_match_missing";
  }
  if (!e.calibration) {return "calibration_missing_or_invalid";}
  if (!e.odometry) {return "image_time_odometry_missing";}
  if (!e.historical_tf) {return "historical_tf_unavailable";}
  return e.finite_tf ? "" : "nonfinite_image_time_tf";
}

bool complete_accounting(size_t received, size_t accepted, size_t dropped, size_t pending,
  size_t accepted_records, size_t drop_records, size_t overflow)
{
  return pending == 0 && received == accepted + dropped && accepted_records == accepted &&
         drop_records == dropped && overflow == 0;
}

bool source_contract(bool completed, size_t accepted, bool exact_sources, bool accounting,
  bool bounds, bool headers)
{return completed && accepted >= 2 && exact_sources && accounting && bounds && headers;}

bool retry_expired(double seconds) {return !std::isfinite(seconds) || seconds > 2.0;}

bool same_source_header(const std_msgs::msg::Header & a, const std_msgs::msg::Header & b)
{
  return stamp_ns(a.stamp) > 0 && stamp_ns(a.stamp) == stamp_ns(b.stamp) &&
         a.frame_id == b.frame_id;
}

bool history_bounds(size_t rgb, size_t depth, size_t odom, size_t pending,
  size_t records, size_t dropped)
{
  return rgb <= 1600 && depth <= 1600 && odom <= 1600 && pending <= 128 &&
         records <= 20000 && dropped <= kMaximumRejectionRecords;
}

volatile std::sig_atomic_t interruption_signal = 0;

void record_interruption(int signal)
{
  interruption_signal = signal;
}

double elapsed(Steady::time_point since)
{
  return std::chrono::duration<double>(Steady::now() - since).count();
}

bool finite_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(norm) && std::abs(norm - 1.0) < 0.01;
}

bool finite_transform(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & t = transform.transform.translation;
  return std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
         finite_quaternion(transform.transform.rotation);
}

double optical_heading(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.y * q.z - q.w * q.x), 2 * (q.x * q.z + q.w * q.y));
}

Json statistics(std::vector<double> values)
{
  if (values.empty()) {return {{"count", 0}};}
  std::sort(values.begin(), values.end());
  const auto percentile = [&values](double p) {
      return values[static_cast<size_t>(std::ceil(p * values.size())) - 1];
    };
  return {{"count", values.size()}, {"minimum", values.front()},
    {"median", percentile(0.5)}, {"p95", percentile(0.95)}, {"maximum", values.back()}};
}

struct Counter
{
  size_t count = 0;
  int64_t first = 0, last = 0;
  void add(int64_t stamp)
  {
    if (count++ == 0) {first = stamp;}
    last = stamp;
  }
  Json json(double wall_seconds) const
  {
    return {{"count", count}, {"first_source_ns", first}, {"last_source_ns", last},
      {"source_span_sim_hz", count > 1 && last > first ?
        (count - 1) * 1e9 / static_cast<double>(last - first) : 0.0},
      {"wall_hz", wall_seconds > 0 ? count / wall_seconds : 0.0}};
  }
};

struct HeaderSample
{
  int64_t stamp;
  std::string frame;
};

struct Pending
{
  vision_msgs::msg::Detection2DArray::ConstSharedPtr message;
  int64_t arrival_ns;
  Steady::time_point arrival_wall;
  std::string reason;
};

struct ParameterQuery
{
  std::string node;
  std::vector<std::string> names;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr client;
  bool requested = false;
  Json values = Json::object();
};

class EnvironmentHistoryProbe : public rclcpp::Node
{
public:
  EnvironmentHistoryProbe()
  : Node("environment_history_probe"), previous_wall_(Steady::now()), clock_progress_wall_(previous_wall_),
    buffer_(get_clock(), tf2::durationFromSec(12)), listener_(buffer_, this, false)
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("environment_probe requires use_sim_time:=true");
    }
    duration_ = declare_parameter<double>("duration_wall_sec", 15.0);
    warmup_sec_ = declare_parameter<double>("warmup_sim_sec", 0.5);
    output_ = declare_parameter<std::string>("output_path", "");
    amcl_topic_ = declare_parameter<std::string>("amcl_topic", "/amcl_pose");
    require_motion_ = declare_parameter<bool>("require_motion", false);
    source_identity_ = declare_parameter<std::string>("source_identity", "unrecorded");
    if (!std::isfinite(duration_) || duration_ < 3 || duration_ > 3600 ||
      !std::isfinite(warmup_sec_) || warmup_sec_ < 0 || warmup_sec_ > 10 || output_.empty() ||
      amcl_topic_.empty() || std::filesystem::exists(output_))
    {
      throw std::runtime_error(
          "Require new output_path, duration_wall_sec in [3,3600], warmup_sim_sec in [0,10], amcl_topic");
    }
    warmup_ns_ = static_cast<int64_t>(warmup_sec_ * 1e9);
    const auto parent = std::filesystem::path(output_).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    // Check /amcl explicitly; record the final graph again after discovery.
    initial_graph_ = graph_topics();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
        ++map_count_;
        const auto & origin = map->info.origin;
        map_valid_ = map->header.frame_id == "map" && map->info.width > 0 &&
        map->info.height > 0 && std::isfinite(map->info.resolution) &&
        map->info.resolution > 0 && finite_quaternion(origin.orientation) &&
        std::isfinite(origin.position.x) && std::isfinite(origin.position.y) &&
        std::isfinite(origin.position.z) &&
        map->data.size() == static_cast<size_t>(map->info.width) * map->info.height &&
        std::any_of(map->data.begin(), map->data.end(), [](int8_t cell) {return cell == 0;});
        map_info_ = {{"frame", map->header.frame_id}, {"width", map->info.width},
          {"height", map->info.height}, {"resolution_m", map->info.resolution},
          {"origin", {origin.position.x, origin.position.y}}, {"valid", map_valid_}};
      });
    amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      amcl_topic_, rclcpp::QoS(10).reliable().transient_local(),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose) {
        ++amcl_count_;
        amcl_ = *pose;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {
        const auto stamp = stamp_ns(odom->header.stamp);
        const auto & speed = odom->twist.twist;
        if (stamp <= 0 || !std::isfinite(speed.linear.x) || !std::isfinite(speed.linear.y) ||
        !std::isfinite(speed.angular.z)) {++invalid_odometry_; return;}
        odom_counter_.add(stamp);
        odometry_.push_back(*odom);
        while (odometry_.size() > 1600 || (!odometry_.empty() &&
        stamp - stamp_ns(odometry_.front().header.stamp) > kHistoryNs))
        {odometry_.pop_front();}
        high_odom_ = std::max(high_odom_, odometry_.size());
      });
    rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/rgbd_camera/image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
        const auto stamp = stamp_ns(image->header.stamp);
        rgb_.add(stamp);
        const bool valid = image->width == 320 && image->height == 240 &&
        image->encoding == "rgb8" && image->header.frame_id == kOptical && stamp > 0 &&
        image->step >= image->width * 3 && image->data.size() >= image->step * image->height;
        if (!valid) {++invalid_rgb_;}
        add_header(rgb_headers_, stamp, image->header.frame_id);
        high_rgb_ = std::max(high_rgb_, rgb_headers_.size());
        rgb_info_ = image_info(*image);
      });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/rgbd_camera/depth_image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
        const auto stamp = stamp_ns(image->header.stamp);
        depth_.add(stamp);
        const bool valid = image->width == 320 && image->height == 240 &&
        image->encoding == "32FC1" && image->header.frame_id == kOptical && stamp > 0 &&
        image->step >= image->width * 4 && image->data.size() >= image->step * image->height;
        if (!valid) {++invalid_depth_;}
        add_header(depth_headers_, stamp, image->header.frame_id);
        high_depth_ = std::max(high_depth_, depth_headers_.size());
        depth_info_ = image_info(*image);
        if (valid && !have_depth_values_) {sample_depth_values(*image);}
      });
    camera_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/rgbd_camera/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera) {
        ++camera_count_;
        camera_ = *camera;
        sensor_msgs::msg::Image geometry;
        geometry.width = 320; geometry.height = 240; geometry.header.frame_id = kOptical;
        calibration_valid_ = stamp_ns(camera->header.stamp) > 0 &&
        search_perception::valid_calibration(*camera, geometry) &&
        std::abs(camera->k[0] - 221.76500407999384) < 0.001 &&
        std::abs(camera->k[4] - 221.76500407999382) < 0.001 &&
        std::abs(camera->k[2] - 160) < 0.001 && std::abs(camera->k[5] - 120) < 0.001;
        if (!calibration_valid_) {++invalid_calibration_;}
      });
    detection_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      "/people/detections", rclcpp::SensorDataQoS(),
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr message) {detection(message);});
    marker_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/people/markers", rclcpp::QoS(1).reliable().transient_local(),
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr markers) {
        marker_snapshot(*markers);
                                                                                                      });
    add_query("/person_detector", {"use_sim_time", "confidence_threshold", "max_rate_hz",
        "cpu_threads", "inference_size"});
    add_query("/search", {"use_sim_time", "min_confidence", "depth_tolerance_sec",
        "max_detection_age_sec"});
    add_query("/navigator", {"use_sim_time"});
  }

  double duration() const {return duration_;}

  void stop_collection() {collecting_ = false;}

  void tick()
  {
    const auto current = now().nanoseconds();
    const auto wall = Steady::now();
    if (current > 0 && first_clock_ == 0) {first_clock_ = current;}
    if (current > last_clock_) {++clock_progressions_; clock_progress_wall_ = wall;}
    if (current < last_clock_) {++clock_rewinds_;}
    if (collecting_ && first_clock_ > 0 && !odometry_.empty()) {
      const auto & odom = odometry_.back();
      const auto stamp = stamp_ns(odom.header.stamp);
      if (current >= stamp && current - stamp <= 500000000LL) {
        const std::string phase = moving(odom) ? "motion" : "stationary";
        wall_exposure_[phase] += std::chrono::duration<double>(wall - previous_wall_).count();
        if (current > last_clock_ && last_clock_ > 0) {
          sim_exposure_[phase] += (current - last_clock_) * 1e-9;
        }
      }
    }
    last_clock_ = current; previous_wall_ = wall;
    for (auto & query : parameter_queries_) {
      if (query.requested || !query.client->service_is_ready()) {continue;}
      auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
      request->names = query.names;
      query.requested = true;
      const auto node = query.node;
      query.client->async_send_request(request,
        [this, node](rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture future) {
          for (auto & entry : parameter_queries_) {
            if (entry.node != node) {continue;}
            const auto values = future.get()->values;
            for (size_t i = 0; i < std::min(values.size(), entry.names.size()); ++i) {
              const auto & value = values[i];
              using Type = rcl_interfaces::msg::ParameterType;
              if (value.type == Type::PARAMETER_BOOL) {
                entry.values[entry.names[i]] = value.bool_value;
              } else if (value.type == Type::PARAMETER_INTEGER) {
                entry.values[entry.names[i]] = value.integer_value;
              } else if (value.type == Type::PARAMETER_DOUBLE &&
              std::isfinite(value.double_value))
              {
                entry.values[entry.names[i]] = value.double_value;
              } else {entry.values[entry.names[i]] = nullptr;}
            }
          }
        });
    }
    for (auto it = pending_.begin(); it != pending_.end(); ) {
      if (current - stamp_ns(it->message->header.stamp) > kMaximumAgeNs ||
        retry_expired(elapsed(it->arrival_wall)))
      {
        if (current - stamp_ns(it->message->header.stamp) > kMaximumAgeNs) {
          it->reason = "stale_or_future_array";
        }
        ++rejections_[it->reason];
        record_drop(*it, it->reason, "rejected");
        it = pending_.erase(it);
      } else if (resolve(*it)) {it = pending_.erase(it);} else {++it;}
    }
  }

  bool finish(double wall_seconds, double collection_wall_seconds)
  {
    tick();
    const size_t pending_finalized = pending_.size();
    for (const auto & input : pending_) {
      ++rejections_["end_of_probe_" + input.reason];
      record_drop(input, "end_of_probe_" + input.reason, "rejected");
    }
    pending_.clear();
    const auto current = now().nanoseconds();
    const auto amcl_stamp = stamp_ns(amcl_.header.stamp);
    const auto & pose = amcl_.pose.pose;
    bool covariance_finite = true;
    for (double value : amcl_.pose.covariance) {covariance_finite &= std::isfinite(value);}
    const double amcl_age = (current - amcl_stamp) * 1e-9;
    const bool amcl_valid = amcl_count_ > 0 && amcl_.header.frame_id == "map" &&
      amcl_stamp > 0 && amcl_age >= -0.1 && amcl_age <= 60 &&
      std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
      std::isfinite(pose.position.z) &&
      finite_quaternion(pose.orientation) && covariance_finite &&
      amcl_.pose.covariance[0] >= -1e-9 && amcl_.pose.covariance[0] <= 0.25 &&
      amcl_.pose.covariance[7] >= -1e-9 && amcl_.pose.covariance[7] <= 0.25 &&
      amcl_.pose.covariance[35] >= -1e-9 && amcl_.pose.covariance[35] <= 0.12;
    Json tf = Json::object();
    bool tf_chain = true;
    for (const auto & pair : std::vector<std::pair<std::string, std::string>>{
        {"map", "odom"}, {"odom", "base_link"}, {"base_link", kOptical}})
    {
      const auto key = pair.first + "_from_" + pair.second;
      try {
        const auto transform = buffer_.lookupTransform(pair.first, pair.second, tf2::TimePointZero);
        const bool valid = finite_transform(transform);
        tf[key] = {{"available", true}, {"finite", valid},
          {"stamp_ns", stamp_ns(transform.header.stamp)},
          {"translation", {transform.transform.translation.x, transform.transform.translation.y,
              transform.transform.translation.z}},
          {"rotation_xyzw", {transform.transform.rotation.x,
              transform.transform.rotation.y, transform.transform.rotation.z,
              transform.transform.rotation.w}}};
        tf_chain &= valid;
      } catch (const tf2::TransformException & error) {
        tf[key] = {{"available", false}, {"reason", error.what()}}; tf_chain = false;
      }
    }
    Json parameters = Json::object();
    for (const auto & query : parameter_queries_) {
      parameters[query.node] = {{"request_sent", query.requested}, {"values", query.values}};
    }
    const auto detector = parameters["/person_detector"]["values"];
    const auto search = parameters["/search"]["values"];
    const auto sim_parameter = [](const Json & values) {
        return values.contains("use_sim_time") && values["use_sim_time"].is_boolean() &&
               values["use_sim_time"].get<bool>();
      };
    bool simulated_time = sim_parameter(detector) && sim_parameter(search);
    if (parameters["/navigator"]["request_sent"].get<bool>()) {
      simulated_time &= sim_parameter(parameters["/navigator"]["values"]);
    }
    const bool consistent_thresholds = detector.contains("confidence_threshold") &&
      search.contains("min_confidence") && detector["confidence_threshold"].is_number() &&
      search["min_confidence"].is_number() &&
      std::abs(detector["confidence_threshold"].get<double>() -
        search["min_confidence"].get<double>()) < 1e-9;
    const auto graph = graph_topics();
    const auto map_endpoints = endpoints("/map");
    const auto amcl_endpoints = endpoints(amcl_topic_);
    const bool amcl_graph = graph.contains(amcl_topic_) &&
      std::find(graph[amcl_topic_].begin(), graph[amcl_topic_].end(),
      "geometry_msgs/msg/PoseWithCovarianceStamped") != graph[amcl_topic_].end() &&
      !amcl_endpoints.empty();
    const bool clock_progression = clock_progressions_ >= 2 && last_clock_ > first_clock_ &&
      clock_rewinds_ == 0 && elapsed(clock_progress_wall_) <= 3;
    const auto fresh = [current](int64_t source, double limit) {
        return source > 0 && current - source >= -100000000LL &&
               (current - source) * 1e-9 <= limit;
      };
    const bool camera_contract = rgb_.count > 0 && depth_.count > 0 && camera_count_ > 0 &&
      invalid_rgb_ == 0 && invalid_depth_ == 0 && invalid_calibration_ == 0 && calibration_valid_ &&
      fresh(rgb_.last, 0.5) && fresh(depth_.last, 0.5) &&
      fresh(stamp_ns(camera_.header.stamp), 0.5) && fresh(last_detection_, 5);
    const auto ages = statistics(ages_);
    const bool exact_sources = processed_.count >= 2 && timestamp_tf_ == processed_.count &&
      rgb_matches_ == processed_.count && depth_matches_ == processed_.count;
    const bool headers_preserved = processed_.count >= 2 &&
      box_header_mismatches_ == 0 && malformed_arrays_ == 0;
    const bool accounting = complete_accounting(arrays_received_, processed_.count,
      drop_decisions_, pending_.size(), records_.size(), rejection_records_.size(),
      rejection_record_overflow_ + accepted_record_overflow_);
    const bool limits_respected = history_bounds(high_rgb_, high_depth_, high_odom_,
      high_pending_, records_.size(), rejection_records_.size());
    const bool bounded_history = exact_sources && accounting && limits_respected &&
      ages.contains("maximum") && ages["maximum"].get<double>() <= 5 &&
      max_decision_age_ns_ <= kMaximumAgeNs && search.contains("max_detection_age_sec") &&
      search["max_detection_age_sec"].is_number() &&
      search["max_detection_age_sec"].get<double>() <= 7;
    Json a4 = {{"map_verified", map_valid_ && !map_endpoints.empty()},
      {"amcl_verified", amcl_valid && amcl_graph}, {"clock_progression", clock_progression},
      {"camera_contract", camera_contract},
      {"tf_chain", tf_chain && timestamp_tf_ > 0 && fresh(odom_counter_.last, 0.5)},
      {"simulated_time", simulated_time}};
    Json b3 = {{"perception_during_motion", phase_counts_["motion"].count >= 2},
      {"image_time_tf", exact_sources}, {"preserved_headers", headers_preserved},
      {"bounded_history", bounded_history},
      {"processed_images", processed_.count},
      {"processing_rate_sim_hz", processed_.json(wall_seconds)["source_span_sim_hz"]},
      {"max_latency_sim_sec", ages.value("maximum", -1.0)}};
    bool a4_pass = true;
    for (const auto & value : a4) {a4_pass &= value.get<bool>();}
    const bool interrupted = interruption_signal != 0;
    const bool collection_completed = !interrupted && collection_wall_seconds >= duration_;
    const bool historical = source_contract(collection_completed, processed_.count,
      exact_sources, accounting, bounded_history, headers_preserved);
    const bool b3_pass = historical && consistent_thresholds && camera_contract &&
      clock_progression && tf_chain && invalid_markers_ == 0 && phase_counts_["motion"].count >= 2 &&
      processed_.json(wall_seconds)["source_span_sim_hz"].get<double>() >= 0.001 &&
      ages.value("maximum", -1.0) >= 0 && ages.value("maximum", -1.0) <= 5;
    const bool pass = collection_completed && a4_pass && historical && consistent_thresholds &&
      invalid_odometry_ == 0 && marker_arrays_ > 0 && invalid_markers_ == 0 &&
      (!require_motion_ || b3_pass);
    Json phases = Json::object();
    for (const std::string phase : {"motion", "stationary"}) {
      const double sim_exposure = sim_exposure_[phase];
      const double wall_exposure = wall_exposure_[phase];
      phases[phase] = {{"processed", phase_counts_[phase].json(wall_seconds)},
        {"exposure_sim_sec", sim_exposure}, {"exposure_wall_sec", wall_exposure},
        {"processed_per_exposure_sim_sec",
          sim_exposure > 0 ? phase_counts_[phase].count / sim_exposure : 0},
        {"processed_per_exposure_wall_sec",
          wall_exposure > 0 ? phase_counts_[phase].count / wall_exposure : 0},
        {"arrival_age_sim_sec", statistics(phase_ages_[phase])}};
    }
    Json result = {{"schema_version", 1}, {"tool", "environment_history_probe"},
      {"read_only", true}, {"motion_goals_sent", false},
      {"source_safety_protocol_version", 2},
      {"collector_publishes_no_points", true},
      {"production_no_fake_points_verified", false},
      {"requires_production_corrob", true},
      {"b3_acceptance_gate_pass_claimed", false},
      {"source_contract_scope", "Independent received-source safety only; production behavior and positive-box witnesses require separate corroboration. Old captures retain v1 failed status."},
      {"collector_source_sha256", HISTORY_COLLECTOR_SOURCE_SHA},
      {"perception_source_sha256", HISTORY_PERCEPTION_SOURCE_SHA},
      {"perception_header_sha256", HISTORY_PERCEPTION_HEADER_SHA},
      {"copied_baseline_source_sha256",
        "32aca8dc4af13489d3cfbe938a1db08eefb9b5e78dc06600aeb9e5fc9bcc9cb3"},
      {"source_context_identity", source_identity_},
      {"source_identity_note",
        "Caller-supplied production context; the independent collector has its own collector_source_sha256."},
      {"source_identity", source_identity_}, {"require_motion", require_motion_},
      {"warmup_sim_sec", warmup_sec_}, {"warmup_source_cutoff_ns", warmup_cutoff_ns()},
      {"wall_duration_sec", wall_seconds}, {"collection_wall_sec", collection_wall_seconds},
      {"planned_collection_wall_sec", duration_}, {"collection_completed", collection_completed},
      {"interrupted", interrupted}, {"interruption_signal", static_cast<int>(interruption_signal)},
      {"use_sim_time", true}, {"first_clock_ns", first_clock_}, {"last_clock_ns", last_clock_},
      {"clock_progressions", clock_progressions_}, {"clock_rewinds", clock_rewinds_},
      {"clock_last_progress_wall_age_sec", elapsed(clock_progress_wall_)},
      {"initial_amcl_graph", initial_graph_}, {"final_amcl_graph", graph},
      {"configured_amcl_topic", amcl_topic_}, {"map", map_info_},
      {"map_publishers", map_endpoints}, {"amcl_publishers", amcl_endpoints},
      {"amcl", {{"samples", amcl_count_}, {"frame", amcl_.header.frame_id},
          {"stamp_ns", amcl_stamp}, {"age_sim_sec", amcl_age},
          {"position_xy", {pose.position.x, pose.position.y}},
          {"covariance", amcl_.pose.covariance}, {"valid", amcl_valid}}},
      {"rgb", rgb_info_}, {"depth", depth_info_}, {"depth_sample", depth_values_},
      {"calibration", {{"samples", camera_count_}, {"frame", camera_.header.frame_id},
          {"stamp_ns", stamp_ns(camera_.header.stamp)}, {"k", camera_.k}, {"d", camera_.d},
          {"r", camera_.r}, {"p", camera_.p}, {"valid", calibration_valid_}}},
      {"registration_note",
        "Matching metadata/timestamps are observed here; shared RGB-D sensor registration requires the separately recorded active model inspection."},
      {"streams", {{"rgb", rgb_.json(wall_seconds)}, {"depth", depth_.json(wall_seconds)},
          {"odometry", odom_counter_.json(wall_seconds)},
          {"processed", processed_.json(wall_seconds)}}},
      {"node_parameters", parameters}, {"thresholds_consistent", consistent_thresholds},
      {"tf_chain", tf}, {"timestamp_tf_success", timestamp_tf_},
      {"detection_rgb_header_matches", rgb_matches_}, {"detection_depth_matches", depth_matches_},
      {"box_header_mismatches", box_header_mismatches_}, {"malformed_arrays", malformed_arrays_},
      {"warmup_sources_before_history", before_history_},
      {"duplicate_or_reordered_arrays", duplicate_arrays_},
      {"arrays_received_during_collection", arrays_received_},
      {"outcome_counts", outcomes_}, {"complete_outcome_accounting", accounting},
      {"all_inputs_available", arrays_received_ > 0 && drop_decisions_ == 0 && accounting},
      {"post_warmup_history_available", rejections_.empty()},
      {"availability", {{"accepted", processed_.count}, {"dropped", drop_decisions_},
          {"accepted_fraction_all_received", arrays_received_ > 0 ?
            double(processed_.count) / arrays_received_ : 0.0},
          {"note", "Availability only, not a reliability or safety acceptance threshold; warmup and rejected sources remain counted."}}},
      {"empty_processed_arrays", empty_arrays_}, {"rejections", rejections_},
      {"rejection_records", rejection_records_},
      {"dropped_source_decisions", drop_decisions_},
      {"rejection_record_overflow", rejection_record_overflow_},
      {"rejection_records_complete", rejection_record_overflow_ == 0},
      {"accepted_record_overflow", accepted_record_overflow_},
      {"accepted_records_complete", accepted_record_overflow_ == 0},
      {"pending_at_finish", pending_.size()},
      {"pending_finalized_as_rejections", pending_finalized},
      {"positive_boxes_with_verified_headers", verified_positive_boxes_},
      {"positive_box_header_witness_observed", verified_positive_boxes_ > 0},
      {"high_water", {{"rgb_headers", high_rgb_}, {"depth_headers", high_depth_},
          {"odometry", high_odom_}, {"pending", high_pending_},
          {"accepted_records", records_.size()}, {"dropped_records", rejection_records_.size()}}},
      {"maximum_accepted_decision_age_sim_sec", max_decision_age_ns_ * 1e-9},
      {"arrival_age_sim_sec", ages}, {"depth_delta_sec", statistics(depth_deltas_)},
      {"phase_measurements", phases}, {"image_latest_yaw_difference_rad", statistics(yaw_deltas_)},
      {"hypothetical_3m_ray_displacement_m", statistics(ray_deltas_)},
      {"hypothetical_ray_is_localization_accuracy", false},
      {"marker_arrays", marker_arrays_}, {"deleteall_snapshots", deleteall_snapshots_},
      {"marker_ids", marker_ids_}, {"marker_positions", marker_positions_},
      {"invalid_markers", invalid_markers_},
      {"invalid_inputs", {{"rgb", invalid_rgb_}, {"depth", invalid_depth_},
          {"calibration", invalid_calibration_}, {"odometry", invalid_odometry_}}},
      {"limits", {{"header_samples_per_stream", 1600}, {"header_history_sim_sec", 12},
          {"odometry_samples", 1600}, {"pending_arrays", 128}, {"recorded_array_samples", 20000},
          {"marker_ids", 1024}, {"array_retry_wall_sec", 2}, {"final_drain_wall_sec", 1},
          {"tf_cache_sim_sec", 12}, {"rejection_records", kMaximumRejectionRecords}}},
      {"processed_records", records_}, {"a4_metrics", a4}, {"b3_metrics", b3},
      {"a4_contract_pass", a4_pass}, {"b3_motion_source_contract_pass", b3_pass}, {"pass", pass},
      {"pass_scope", "Collector observation/source contract only; never sufficient by itself for B3 production acceptance."},
      {"interpretation",
        "This independent collector checks received data and image-time TF availability. Production-localization behavior must additionally be corroborated by search logs/tests; it cannot certify GUI rendering, truth accuracy or mission success."}};
    // A signal during the final graph/JSON work must also preserve partial
    // measurements as incomplete, with the ROS context still valid for queries.
    if (interruption_signal != 0) {
      result["interrupted"] = true;
      result["interruption_signal"] = static_cast<int>(interruption_signal);
      result["collection_completed"] = false;
      result["pass"] = false;
    }
    std::ofstream file(output_ + ".tmp");
    file << result.dump(2) << '\n'; file.close();
    if (!file) {throw std::runtime_error("Cannot write environment probe JSON");}
    std::filesystem::rename(output_ + ".tmp", output_);
    std::cout << result.dump(2) << std::endl;
    return result["pass"].get<bool>();
  }

private:
  int64_t warmup_cutoff_ns() const
  {
    return first_clock_ > 0 ? first_clock_ + warmup_ns_ : 0;
  }

  void record_drop(const Pending & input, const std::string & reason,
    const std::string & disposition)
  {
    ++drop_decisions_;
    ++outcomes_[disposition];
    if (rejection_records_.size() >= kMaximumRejectionRecords) {
      ++rejection_record_overflow_;
      return;
    }
    const auto & header = input.message->header;
    const auto source = stamp_ns(header.stamp);
    Json history = {
      {"first_clock_ns", first_clock_}, {"warmup_source_cutoff_ns", warmup_cutoff_ns()},
      {"first_received_rgb_ns", rgb_.first}, {"first_received_depth_ns", depth_.first},
      {"first_received_odometry_ns", odom_counter_.first},
      {"retained_rgb_first_ns", rgb_headers_.empty() ? 0 : rgb_headers_.front().stamp},
      {"retained_rgb_last_ns", rgb_headers_.empty() ? 0 : rgb_headers_.back().stamp},
      {"retained_depth_first_ns", depth_headers_.empty() ? 0 : depth_headers_.front().stamp},
      {"retained_depth_last_ns", depth_headers_.empty() ? 0 : depth_headers_.back().stamp},
      {"retained_odometry_first_ns", odometry_.empty() ? 0 : stamp_ns(odometry_.front().header.stamp)},
      {"retained_odometry_last_ns", odometry_.empty() ? 0 : stamp_ns(odometry_.back().header.stamp)},
      {"rgb_headers", rgb_headers_.size()}, {"depth_headers", depth_headers_.size()},
      {"odometry_samples", odometry_.size()}};
    const auto nearest_header = [source](const auto & headers) {
        Json nearest = nullptr;
        int64_t delta = std::numeric_limits<int64_t>::max();
        for (const auto & h : headers) {
          if (h.frame == kOptical && std::abs(h.stamp - source) < std::abs(delta)) {
            delta = h.stamp - source;
            nearest = {{"source_ns", h.stamp}, {"delta_ns", delta}, {"frame", h.frame}};
          }
        }
        return nearest;
      };
    history["nearest_rgb"] = nearest_header(rgb_headers_);
    history["nearest_depth"] = nearest_header(depth_headers_);
    Json source_tf = {{"attempted", source > 0}};
    if (source > 0) {
      try {
        const auto transform = buffer_.lookupTransform("map", kOptical, rclcpp::Time(source));
        source_tf["available"] = true;
        source_tf["finite"] = finite_transform(transform);
        source_tf["transform_source_ns"] = stamp_ns(transform.header.stamp);
      } catch (const tf2::TransformException & error) {
        source_tf["available"] = false;
        source_tf["reason"] = error.what();
      }
    }
    // Diagnostic only: pair the historical failure with a latest-common-time
    // lookup from this SAME receiver buffer during this drop decision. Never
    // substitute this transform for source-time localization or acceptance.
    Json latest_tf = {{"attempted", true}, {"diagnostic_only", true},
      {"used_for_localization", false}, {"same_buffer_as_image_time_lookup", true},
      {"target_frame", "map"}, {"source_frame", kOptical},
      {"lookup_started_ns", now().nanoseconds()}};
    try {
      const auto transform = buffer_.lookupTransform("map", kOptical, tf2::TimePointZero);
      latest_tf["available"] = true;
      latest_tf["finite"] = finite_transform(transform);
      latest_tf["latest_common_source_ns"] = stamp_ns(transform.header.stamp);
    } catch (const tf2::TransformException & error) {
      latest_tf["available"] = false;
      latest_tf["finite"] = false;
      latest_tf["reason"] = error.what();
    }
    latest_tf["lookup_completed_ns"] = now().nanoseconds();
    rejection_records_.push_back({{"source_ns", source}, {"frame", header.frame_id},
      {"raw_source_sec", header.stamp.sec}, {"raw_source_nanosec", header.stamp.nanosec},
      {"arrival_ns", input.arrival_ns}, {"decision_ns", now().nanoseconds()},
      {"pending_wall_sec", elapsed(input.arrival_wall)},
      {"reason", reason}, {"disposition", disposition}, {"boxes", input.message->detections.size()},
      {"history_at_decision", history}, {"image_time_tf_at_decision", source_tf},
      {"latest_time_tf_at_decision", latest_tf}});
  }

  static bool moving(const nav_msgs::msg::Odometry & odom)
  {
    return std::hypot(odom.twist.twist.linear.x, odom.twist.twist.linear.y) > 0.02 ||
           std::abs(odom.twist.twist.angular.z) > 0.03;
  }

  static Json image_info(const sensor_msgs::msg::Image & image)
  {
    return {{"frame", image.header.frame_id}, {"width", image.width}, {"height", image.height},
      {"encoding", image.encoding}, {"step", image.step}, {"bigendian", image.is_bigendian}};
  }

  static void add_header(
    std::deque<HeaderSample> & history, int64_t stamp,
    const std::string & frame)
  {
    history.push_back({stamp, frame});
    while (history.size() > 1600 ||
      (!history.empty() && stamp - history.front().stamp > kHistoryNs))
    {
      history.pop_front();
    }
  }

  void add_query(const std::string & node, const std::vector<std::string> & names)
  {
    parameter_queries_.push_back({node, names,
        create_client<rcl_interfaces::srv::GetParameters>(node + "/get_parameters"), false,
        Json::object()});
  }

  Json graph_topics()
  {
    const auto graph = get_topic_names_and_types();
    Json result = Json::object();
    for (const auto & topic : std::vector<std::string>{"/amcl", "/amcl_pose", amcl_topic_}) {
      const auto it = graph.find(topic);
      result[topic] = it == graph.end() ? Json::array() : Json(it->second);
    }
    return result;
  }

  Json endpoints(const std::string & topic)
  {
    Json result = Json::array();
    for (const auto & endpoint : get_publishers_info_by_topic(topic)) {
      const auto qos = endpoint.qos_profile().get_rmw_qos_profile();
      result.push_back({{"node", endpoint.node_namespace() + "/" + endpoint.node_name()},
          {"message_type", endpoint.topic_type()},
          {"qos_reliability", static_cast<int>(qos.reliability)},
          {"qos_durability", static_cast<int>(qos.durability)},
          {"qos_history", static_cast<int>(qos.history)}, {"qos_depth", qos.depth},
          {"qos_reliability_name", qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE ?
            "RELIABLE" : (qos.reliability ==
            RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT ? "BEST_EFFORT" : "OTHER")},
          {"qos_durability_name", qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL ?
            "TRANSIENT_LOCAL" : (qos.durability ==
            RMW_QOS_POLICY_DURABILITY_VOLATILE ? "VOLATILE" : "OTHER")}});
    }
    return result;
  }

  void sample_depth_values(const sensor_msgs::msg::Image & image)
  {
    size_t finite = 0, positive_inf = 0, nan = 0, nonpositive = 0;
    double minimum = std::numeric_limits<double>::infinity(), maximum = 0;
    const uint16_t one = 1;
    const bool host_big = reinterpret_cast<const uint8_t *>(&one)[0] == 0;
    for (uint32_t v = 0; v < image.height; ++v) {
      for (uint32_t u = 0; u < image.width; ++u) {
        uint8_t bytes[4];
        const auto offset = static_cast<size_t>(v) * image.step + u * 4;
        std::memcpy(bytes, image.data.data() + offset, 4);
        if (host_big != static_cast<bool>(image.is_bigendian)) {std::reverse(bytes, bytes + 4);}
        float value;
        std::memcpy(&value, bytes, 4);
        if (std::isnan(value)) {++nan;} else if (std::isinf(value) && value > 0) {
          ++positive_inf;
        } else if (value <= 0) {++nonpositive;} else if (std::isfinite(value)) {
          ++finite; minimum = std::min(minimum, double(value));
          maximum = std::max(maximum, double(value));
        }
      }
    }
    depth_values_ = {{"source_ns", stamp_ns(image.header.stamp)},
      {"finite_positive_pixels", finite},
      {"positive_infinity_pixels", positive_inf}, {"nan_pixels", nan},
      {"nonpositive_pixels", nonpositive},
      {"minimum_finite_m", finite ? Json(minimum) : Json(nullptr)},
      {"maximum_finite_m", finite ? Json(maximum) : Json(nullptr)},
      {"units_basis", "32FC1 depth from separately verified Gazebo RGB-D sensor uses meters"}};
    have_depth_values_ = true;
  }

  void detection(vision_msgs::msg::Detection2DArray::ConstSharedPtr message)
  {
    if (!collecting_) {return;}
    ++arrays_received_;
    const auto source = stamp_ns(message->header.stamp);
    if (source <= 0 || message->header.frame_id != kOptical) {
      ++malformed_arrays_;
      record_drop({message, now().nanoseconds(), Steady::now(), ""},
        "malformed_array_source_header", "malformed");
      return;
    }
    if (source <= last_detection_) {
      ++duplicate_arrays_;
      record_drop({message, now().nanoseconds(), Steady::now(), ""},
        "duplicate_or_reordered_array", "duplicate_or_reordered");
      return;
    }
    last_detection_ = source;
    if (first_clock_ <= 0 || source < warmup_cutoff_ns()) {
      ++before_history_;
      record_drop({message, now().nanoseconds(), Steady::now(), ""},
        "warmup_source_before_cutoff", "warmup_excluded");
      return;
    }
    bool boxes_valid = true;
    for (const auto & box : message->detections) {
      if (!same_source_header(message->header, box.header)) {
        ++box_header_mismatches_;
        boxes_valid = false;
      }
    }
    if (!boxes_valid) {
      ++rejections_["box_source_header_mismatch"];
      record_drop({message, now().nanoseconds(), Steady::now(), ""},
        "box_source_header_mismatch", "rejected"); return;
    }
    if (pending_.size() >= 128) {
      ++rejections_["pending_capacity"];
      record_drop(pending_.front(), "pending_capacity", "rejected");
      pending_.pop_front();
    }
    pending_.push_back({message, now().nanoseconds(), Steady::now(), "not_resolved"});
    high_pending_ = std::max(high_pending_, pending_.size());
  }

  bool resolve(Pending & input)
  {
    const auto & message = *input.message;
    const auto source = stamp_ns(message.header.stamp);
    const double age = (input.arrival_ns - source) * 1e-9;
    SourceEvidence evidence; evidence.source = source; evidence.arrival = input.arrival_ns;
    evidence.decision = now().nanoseconds();
    if (age < -0.1 || age > 5 || evidence.decision < source ||
      evidence.decision - source > kMaximumAgeNs)
    {input.reason = "stale_or_future_array"; return false;}
    const auto rgb = std::find_if(rgb_headers_.begin(), rgb_headers_.end(),
        [source](const auto & h) {
          return h.stamp == source && h.frame == kOptical;
      });
    evidence.rgb = rgb != rgb_headers_.end();
    if (!evidence.rgb) {input.reason = source_problem(evidence); return false;}
    int64_t depth_delta = std::numeric_limits<int64_t>::max();
    for (const auto & depth : depth_headers_) {
      if (depth.frame == kOptical && std::abs(depth.stamp - source) < std::abs(depth_delta)) {
        depth_delta = depth.stamp - source;
      }
    }
    evidence.depth_delta = depth_delta;
    if (depth_delta < -kDepthToleranceNs || depth_delta > kDepthToleranceNs) {
      input.reason = source_problem(evidence); return false;
    }
    evidence.calibration = calibration_valid_;
    if (!evidence.calibration) {input.reason = source_problem(evidence); return false;}
    const nav_msgs::msg::Odometry * nearest = nullptr;
    int64_t odom_delta = std::numeric_limits<int64_t>::max();
    for (const auto & odom : odometry_) {
      const auto delta = std::abs(stamp_ns(odom.header.stamp) - source);
      if (delta < odom_delta) {nearest = &odom; odom_delta = delta;}
    }
    if (!nearest || odom_delta > 150000000LL) {
      input.reason = source_problem(evidence); return false;
    }
    evidence.odometry = true;
    try {
      const auto at_image = buffer_.lookupTransform("map", kOptical, rclcpp::Time(source));
      const auto base = buffer_.lookupTransform("map", "base_link", rclcpp::Time(source));
      evidence.historical_tf = true;
      evidence.finite_tf = finite_transform(at_image) && finite_transform(base);
      if (!evidence.finite_tf) {
        input.reason = source_problem(evidence); return false;
      }
      evidence.rgb = true; evidence.depth_delta = depth_delta;
      evidence.calibration = true; evidence.odometry = true;
      evidence.historical_tf = true; evidence.finite_tf = true;
      evidence.decision = now().nanoseconds();
      input.reason = source_problem(evidence);
      if (!input.reason.empty()) {return false;}
      const std::string phase = moving(*nearest) ? "motion" : "stationary";
      Json row = {{"source_ns", source}, {"arrival_ns", input.arrival_ns}, {"age_sim_sec", age},
        {"decision_ns", evidence.decision},
        {"decision_age_sim_sec", (evidence.decision - source) * 1e-9},
        {"source_lookup_requested_ns", source},
        {"optical_tf_returned_stamp_ns", stamp_ns(at_image.header.stamp)},
        {"base_tf_returned_stamp_ns", stamp_ns(base.header.stamp)},
        {"latest_transform_used_for_acceptance", false},
        {"array_frame", message.header.frame_id},
        {"matched_rgb_source_ns", rgb->stamp}, {"matched_rgb_frame", rgb->frame},
        {"box_source_headers_verified", true},
        {"boxes", message.detections.size()}, {"phase", phase},
        {"depth_delta_sec", depth_delta * 1e-9},
        {"base_xy_yaw_at_image", {base.transform.translation.x, base.transform.translation.y,
            tf2::getYaw(base.transform.rotation)}},
        {"base_translation_at_image", {base.transform.translation.x, base.transform.translation.y,
            base.transform.translation.z}},
        {"base_quaternion_xyzw_at_image", {base.transform.rotation.x, base.transform.rotation.y,
            base.transform.rotation.z, base.transform.rotation.w}},
        {"optical_translation_at_image", {at_image.transform.translation.x,
            at_image.transform.translation.y, at_image.transform.translation.z}},
        {"optical_quaternion_xyzw_at_image", {at_image.transform.rotation.x,
            at_image.transform.rotation.y, at_image.transform.rotation.z,
            at_image.transform.rotation.w}},
        {"odom_source_delta_sec", odom_delta * 1e-9},
        {"linear_speed_mps",
          std::hypot(nearest->twist.twist.linear.x, nearest->twist.twist.linear.y)},
        {"angular_speed_radps", nearest->twist.twist.angular.z}};
      // Latest TF is a DIAGNOSTIC comparison of a hypothetical ray only. No
      // person estimate uses it, and this number is not localization accuracy.
      try {
        const auto latest = buffer_.lookupTransform("map", kOptical, tf2::TimePointZero);
        geometry_msgs::msg::PointStamped ray, image_point, latest_point;
        ray.header = message.header; ray.point.z = 3;
        tf2::doTransform(ray, image_point, at_image); tf2::doTransform(ray, latest_point, latest);
        const double yaw = std::abs(std::remainder(optical_heading(latest.transform.rotation) -
            optical_heading(at_image.transform.rotation), 2 * 3.14159265358979323846));
        const double distance = std::hypot(latest_point.point.x - image_point.point.x,
            latest_point.point.y - image_point.point.y);
        if (std::isfinite(yaw) && std::isfinite(distance)) {
          row["image_latest_yaw_difference_rad"] = yaw;
          row["hypothetical_3m_ray_displacement_m"] = distance;
          if (yaw_deltas_.size() < 20000) {
            yaw_deltas_.push_back(yaw); ray_deltas_.push_back(distance);
          }
        }
      } catch (const tf2::TransformException &) {row["latest_diagnostic_available"] = false;}
      // Diagnostics above must not allow an input to cross its acceptance age
      // or retry deadline unnoticed. Record the actual final decision time.
      evidence.decision = now().nanoseconds();
      input.reason = source_problem(evidence);
      if (!input.reason.empty()) {return false;}
      if (retry_expired(elapsed(input.arrival_wall))) {
        input.reason = "retry_wall_limit"; return false;
      }
      row["decision_ns"] = evidence.decision;
      row["decision_age_sim_sec"] = (evidence.decision - source) * 1e-9;
      ++timestamp_tf_; ++rgb_matches_; ++depth_matches_;
      ++outcomes_["accepted"];
      verified_positive_boxes_ += message.detections.size();
      max_decision_age_ns_ = std::max(max_decision_age_ns_, evidence.decision - source);
      if (message.detections.empty()) {++empty_arrays_;}
      processed_.add(source); phase_counts_[phase].add(source);
      if (records_.size() < 20000) {
        records_.push_back(row); ages_.push_back(age); depth_deltas_.push_back(depth_delta * 1e-9);
        phase_ages_[phase].push_back(age);
      } else {++accepted_record_overflow_;}
      return true;
    } catch (const tf2::TransformException &) {
      input.reason = source_problem(evidence); return false;
    }
  }

  void marker_snapshot(const visualization_msgs::msg::MarkerArray & snapshot)
  {
    ++marker_arrays_;
    if (snapshot.markers.size() > 257) {++invalid_markers_; return;}
    std::set<std::string> this_snapshot;
    for (const auto & marker : snapshot.markers) {
      if (marker.action == visualization_msgs::msg::Marker::DELETEALL) {++deleteall_snapshots_;}
      if (marker.action != visualization_msgs::msg::Marker::ADD) {continue;}
      const auto & p = marker.pose.position;
      const auto key = marker.ns + ":" + std::to_string(marker.id);
      if (key.size() > 128 || (marker_ids_.size() >= 1024 && !marker_ids_.count(key))) {
        ++invalid_markers_; continue;
      }
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        marker.header.frame_id != "map" || marker.id < 0 || !this_snapshot.insert(key).second)
      {++invalid_markers_;}
      marker_ids_.insert(key);
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        marker_positions_[key] = {{"x", p.x}, {"y", p.y}, {"z", p.z},
          {"stamp_ns", stamp_ns(marker.header.stamp)}, {"frame", marker.header.frame_id}};
      }
    }
  }

  double duration_ = 15;
  double warmup_sec_ = 0.5;
  int64_t warmup_ns_ = 500000000LL;
  std::string output_, amcl_topic_, source_identity_;
  bool require_motion_ = false, collecting_ = true, map_valid_ = false;
  bool calibration_valid_ = false, have_depth_values_ = false;
  Steady::time_point previous_wall_, clock_progress_wall_;
  int64_t first_clock_ = 0, last_clock_ = 0, last_detection_ = 0;
  size_t clock_progressions_ = 0, clock_rewinds_ = 0;
  size_t map_count_ = 0, amcl_count_ = 0, camera_count_ = 0;
  size_t invalid_rgb_ = 0, invalid_depth_ = 0, invalid_calibration_ = 0, invalid_odometry_ = 0;
  size_t box_header_mismatches_ = 0, malformed_arrays_ = 0, duplicate_arrays_ = 0;
  size_t before_history_ = 0, timestamp_tf_ = 0, rgb_matches_ = 0, depth_matches_ = 0,
    empty_arrays_ = 0;
  size_t marker_arrays_ = 0, invalid_markers_ = 0, deleteall_snapshots_ = 0;
  Counter rgb_, depth_, processed_, odom_counter_;
  std::map<std::string, Counter> phase_counts_;
  std::map<std::string, double> sim_exposure_, wall_exposure_;
  std::map<std::string, size_t> rejections_;
  std::vector<double> ages_, depth_deltas_, yaw_deltas_, ray_deltas_;
  std::map<std::string, std::vector<double>> phase_ages_;
  std::set<std::string> marker_ids_;
  std::deque<HeaderSample> rgb_headers_, depth_headers_;
  std::deque<nav_msgs::msg::Odometry> odometry_;
  std::deque<Pending> pending_;
  std::vector<ParameterQuery> parameter_queries_;
  geometry_msgs::msg::PoseWithCovarianceStamped amcl_;
  sensor_msgs::msg::CameraInfo camera_;
  Json initial_graph_, map_info_, rgb_info_, depth_info_, depth_values_;
  Json marker_positions_ = Json::object();
  Json records_ = Json::array();
  Json rejection_records_ = Json::array();
  size_t drop_decisions_ = 0, rejection_record_overflow_ = 0;
  size_t arrays_received_ = 0, accepted_record_overflow_ = 0;
  size_t verified_positive_boxes_ = 0;
  size_t high_rgb_ = 0, high_depth_ = 0, high_odom_ = 0, high_pending_ = 0;
  int64_t max_decision_age_ns_ = 0;
  std::map<std::string, size_t> outcomes_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_, depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr marker_sub_;
};

int offline_checks()
{
  int checks = 0;
  const auto check = [&checks](bool value) {
      ++checks; if (!value) {throw std::runtime_error("source-safety offline check " + std::to_string(checks));}
    };
  SourceEvidence good; good.source = 1000000000LL; good.arrival = 5900000000LL;
  good.decision = 6000000000LL; good.depth_delta = 0;
  good.rgb = good.calibration = good.odometry = good.historical_tf = good.finite_tf = true;
  check(source_problem(good).empty());
  auto missing = good; missing.depth_delta = 99000000LL;
  check(source_problem(missing) == "depth_match_missing");
  missing.depth_delta = -102000000LL; check(source_problem(missing) == "depth_match_missing");
  missing = good; missing.historical_tf = false;
  const bool latest_diagnostic_available = true;
  check(latest_diagnostic_available && source_problem(missing) == "historical_tf_unavailable");
  missing = good; missing.finite_tf = false; check(source_problem(missing) == "nonfinite_image_time_tf");
  missing = good; missing.rgb = false; check(source_problem(missing) == "rgb_header_missing");
  missing = good; missing.headers = false; check(source_problem(missing) == "source_header_mismatch");
  for (int64_t delta : {-20000000LL, 20000000LL}) {
    auto edge = good; edge.depth_delta = delta; check(source_problem(edge).empty());
    edge.depth_delta += delta > 0 ? 1 : -1;
    check(source_problem(edge) == "depth_match_missing");
  }
  auto expired = good; ++expired.decision;
  check(source_problem(expired) == "stale_or_future_array");
  expired = good; expired.arrival = good.source + 5000000001LL;
  check(source_problem(expired) == "stale_or_future_array");
  auto future = good; future.decision = good.source - 1;
  check(source_problem(future) == "stale_or_future_array");
  std_msgs::msg::Header array, box; array.stamp.sec = 1; array.frame_id = kOptical; box = array;
  check(same_source_header(array, box)); ++box.stamp.nanosec; check(!same_source_header(array, box));
  box = array; box.frame_id = "wrong"; check(!same_source_header(array, box));
  check(complete_accounting(3, 2, 1, 0, 2, 1, 0));
  check(!complete_accounting(3, 2, 0, 0, 2, 0, 0));
  check(!complete_accounting(3, 2, 1, 1, 2, 1, 0));
  check(!complete_accounting(3, 2, 1, 0, 1, 1, 1));
  check(!complete_accounting(3, 2, 1, 0, 2, 0, 1));
  check(history_bounds(1600, 1600, 1600, 128, 20000, 20000));
  check(!history_bounds(1601, 1600, 1600, 128, 20000, 20000));
  check(!history_bounds(1600, 1600, 1600, 129, 20000, 20000));
  // A safe rejected third source does not invalidate two correct accepted sources.
  check(source_contract(true, 2, true, complete_accounting(3, 2, 1, 0, 2, 1, 0), true, true));
  check(!source_contract(false, 2, true, true, true, true));
  check(!source_contract(true, 0, true, true, true, true));
  check(!source_contract(true, 2, true, false, true, true));
  check(!source_contract(true, 2, true, true, true, false));
  check(!retry_expired(2.0)); check(retry_expired(2.000000001));
  check(retry_expired(std::numeric_limits<double>::quiet_NaN()));
  std::cout << Json({{"checks", checks}, {"passed", true}, {"ROS_initialized", false},
      {"source_safety_protocol_version", 2}, {"live_capture_tested", false}}).dump() << '\n';
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    try {return offline_checks();}
    catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 2;}
  }
  // The default handler shuts down the context before finish() can inspect the
  // graph. Keep it alive until interrupted measurements have been written.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, record_interruption);
  std::signal(SIGTERM, record_interruption);
  int result = 2;
  try {
    auto probe = std::make_shared<EnvironmentHistoryProbe>();
    const auto began = Steady::now();
    rclcpp::WallRate rate(100);
    while (rclcpp::ok() && interruption_signal == 0 && elapsed(began) < probe->duration()) {
      rclcpp::spin_some(probe); probe->tick(); rate.sleep();
    }
    const auto collection_wall_seconds = elapsed(began);
    probe->stop_collection();
    const auto drain = Steady::now();
    while (rclcpp::ok() && interruption_signal == 0 && elapsed(drain) < 1.0) {
      rclcpp::spin_some(probe); probe->tick(); rate.sleep();
    }
    result = probe->finish(elapsed(began), collection_wall_seconds) ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << "environment_probe failed: " << error.what() << std::endl;
  }
  rclcpp::shutdown();
  return result;
}
