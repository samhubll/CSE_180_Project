// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent odometry recording only; no TF, truth, poses or motion commands.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void stop_requested(int signal) {interrupted = signal;}
Json numbers(std::initializer_list<double> values)
{
  Json result = Json::array();
  for (double value : values) {
    if (std::isfinite(value)) {result.push_back(value);} else {
      result.push_back(std::isnan(value) ? "NaN" : (value > 0 ? "+Inf" : "-Inf"));
    }
  }
  return result;
}
rclcpp::NodeOptions observer_options()
{
  rclcpp::NodeOptions options;
  options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)
    .parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  return options;
}
class OdomCapture : public rclcpp::Node
{
public:
  OdomCapture() : Node("validation_odom_capture", observer_options()), began_(Steady::now())
  {
    identity_ = declare_parameter<std::string>("source_identity", "");
    output_ = declare_parameter<std::string>("output_path", "");
    duration_ = declare_parameter<double>("duration_wall_sec", 120.0);
    if (!get_parameter("use_sim_time").as_bool() || identity_.size() != 64 ||
      !std::all_of(identity_.begin(), identity_.end(), [](char c) {
        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');}) ||
      !std::isfinite(duration_) || duration_ < 3 || duration_ > 600 || output_.empty() ||
      std::filesystem::exists(output_) || std::filesystem::exists(output_ + ".tmp"))
    {throw std::runtime_error("Require sim time, 64-hex context identity, NEW output, duration3..600");}
    const auto parent = std::filesystem::path(output_).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    subscription_ = create_subscription<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {record(*message);});
    if (subscription_->get_topic_name() != std::string("/odom")) {
      throw std::runtime_error("Remapping the fixed /odom input is forbidden");
    }
    const int reserved = open((output_ + ".tmp").c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
    if (reserved < 0) {throw std::runtime_error("Cannot exclusively reserve evidence output");}
    close(reserved);
  }
  double wall() const {return std::chrono::duration<double>(Steady::now() - began_).count();}
  bool tick()
  {
    const auto current = now().nanoseconds();
    if (current > last_clock_) {++progressions_; if (first_clock_ == 0) {first_clock_ = current;}}
    if (current < last_clock_) {++rewinds_;}
    last_clock_ = current;
    if (!announced_ && progressions_ >= 2 && valid_ >= 2) {
      announced_ = true; std::cout << "Capture ready: clock progressing and valid odometry received." << std::endl;
    }
    return wall() < duration_;
  }
  int finish()
  {
    const auto publishers = get_node_graph_interface()->get_publisher_names_and_types_by_node(
      get_name(), get_namespace());
    const auto services = get_service_names_and_types_by_node(get_name(), get_namespace());
    const bool complete = interrupted == 0 && wall() >= duration_;
    const bool clock_valid = first_clock_ > 0 && last_clock_ > first_clock_ && progressions_ >= 2 &&
      rewinds_ == 0 && get_clock()->get_clock_type() == RCL_ROS_TIME && get_clock()->ros_time_is_active();
    const bool pass = complete && clock_valid && valid_ >= 2 && malformed_ == 0 && overflow_ == 0 &&
      publishers.empty() && services.empty();
    Json result = {{"schema_version", 1}, {"tool", "odom_capture"}, {"read_only", true},
      {"collector_source_sha256", ODOM_CAPTURE_SOURCE_SHA}, {"source_context_identity", identity_},
      {"use_sim_time", true}, {"topic", "/odom"}, {"qos", "SensorDataQoS/BEST_EFFORT/VOLATILE"},
      {"planned_collection_wall_sec", duration_}, {"collection_wall_sec", wall()},
      {"collection_completed", complete}, {"interrupted", interrupted != 0},
      {"interruption_signal", static_cast<int>(interrupted)}, {"first_clock_ns", first_clock_},
      {"last_clock_ns", last_clock_}, {"clock_progressions", progressions_}, {"clock_rewinds", rewinds_},
      {"received_samples", received_}, {"recorded_samples", samples_.size()}, {"valid_samples", valid_},
      {"malformed_samples", malformed_}, {"bad_headers", bad_headers_}, {"nonfinite_samples", nonfinite_},
      {"nonunit_quaternions", nonunit_}, {"arrival_clock_unavailable", no_arrival_clock_},
      {"duplicate_source_stamps", duplicates_}, {"reordered_source_stamps", reordered_},
      {"maximum_samples", 60000}, {"overflow_samples", overflow_}, {"samples", samples_},
      {"own_publishers", publishers}, {"own_services", services}, {"pass", pass},
      {"interpretation", "Recording checks only. No TF, Gazebo truth, motion commands or calibration accuracy is inferred; independently align source times with validation truth."}};
    std::ofstream file(output_ + ".tmp"); file << result.dump(2) << '\n'; file.close();
    if (!file) {throw std::runtime_error("Cannot write odometry capture");}
    std::filesystem::rename(output_ + ".tmp", output_);
    std::cout << "Recorded " << samples_.size() << " odometry samples; complete=" << complete
              << ", pass=" << pass << "; " << output_ << std::endl;
    return pass ? 0 : 1;
  }
private:
  void record(const nav_msgs::msg::Odometry & message)
  {
    ++received_;
    const auto & stamp = message.header.stamp;
    const int64_t source = stamp.sec >= 0 && stamp.nanosec < 1000000000U ?
      int64_t(stamp.sec) * 1000000000LL + stamp.nanosec : -1;
    const auto & p = message.pose.pose.position; const auto & q = message.pose.pose.orientation;
    const auto & v = message.twist.twist.linear; const auto & w = message.twist.twist.angular;
    const auto values = {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z};
    const bool finite = std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    const bool unit = std::isfinite(norm) && std::abs(norm - 1.0) <= 0.01;
    const bool header = source > 0 && message.header.frame_id == "odom" && message.child_frame_id == "base_link";
    if (!header) {++bad_headers_;} if (!finite) {++nonfinite_;} if (!unit) {++nonunit_;}
    const bool valid = header && finite && unit; if (valid) {++valid_;} else {++malformed_;}
    if (source > 0 && last_source_ > 0) {duplicates_ += source == last_source_; reordered_ += source < last_source_;}
    if (source > 0) {last_source_ = source;}
    const auto arrival = now().nanoseconds(); if (arrival <= 0) {++no_arrival_clock_;}
    if (samples_.size() >= 60000) {++overflow_; return;}
    const auto unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    samples_.push_back({{"source_ns", source}, {"raw_source_sec", stamp.sec}, {"raw_source_nanosec", stamp.nanosec},
      {"header_frame", message.header.frame_id}, {"child_frame", message.child_frame_id},
      {"position_xyz", numbers({p.x, p.y, p.z})}, {"quaternion_xyzw", numbers({q.x, q.y, q.z, q.w})},
      {"linear_velocity_xyz", numbers({v.x, v.y, v.z})}, {"angular_velocity_xyz", numbers({w.x, w.y, w.z})},
      {"arrival_clock_ns", arrival}, {"arrival_wall_sec", wall()}, {"arrival_unix_ns", unix_ns}, {"valid", valid}});
  }
  Steady::time_point began_; double duration_ = 120;
  std::string identity_, output_; bool announced_ = false;
  int64_t first_clock_ = 0, last_clock_ = 0, last_source_ = 0;
  std::size_t progressions_ = 0, rewinds_ = 0, received_ = 0, valid_ = 0, malformed_ = 0,
    bad_headers_ = 0, nonfinite_ = 0, nonunit_ = 0, no_arrival_clock_ = 0, duplicates_ = 0,
    reordered_ = 0, overflow_ = 0;
  Json samples_ = Json::array();
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_requested); std::signal(SIGTERM, stop_requested);
  int result = 2;
  try {
    auto capture = std::make_shared<OdomCapture>();
    rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(capture);
    while (rclcpp::ok() && interrupted == 0 && capture->tick()) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    result = capture->finish(); executor.remove_node(capture);
  } catch (const std::exception & error) {std::cerr << "odom_capture: " << error.what() << std::endl;}
  rclcpp::shutdown(); return result;
}
