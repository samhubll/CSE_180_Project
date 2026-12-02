// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent read-only startup evidence. No truth input or ROS publication.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/msg/particle_cloud.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Cloud = nav2_msgs::msg::ParticleCloud;

class StartupProbe : public rclcpp::Node
{
public:
  StartupProbe() : Node("localization_startup_probe"), began_(Clock::now())
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Probe requires simulated time");
    }
    output_ = declare_parameter<std::string>("output_path", "");
    identity_ = declare_parameter<std::string>("source_identity", "");
    duration_ = declare_parameter<double>("duration_wall_sec", 180.0);
    if (output_.empty() || std::ifstream(output_).good() || identity_.size() != 64 ||
      !std::isfinite(duration_) || duration_ < 10 || duration_ > 600)
    {throw std::runtime_error("Require new output, source identity and10..600wall seconds");}
    amcl_ = create_subscription<Pose>("/amcl_pose", rclcpp::QoS(1).transient_local(),
      [this](const Pose & p) {pose(p, "amcl");});
    initial_ = create_subscription<Pose>("/initialpose", rclcpp::QoS(10),
      [this](const Pose & p) {pose(p, "initialpose");});
    cloud_ = create_subscription<Cloud>("/particle_cloud", rclcpp::SensorDataQoS(),
      [this](const Cloud & c) {particles(c);});
    RCLCPP_INFO(get_logger(), "Read-only localization startup probe armed");
  }
  double wall() const {return std::chrono::duration<double>(Clock::now() - began_).count();}
  bool done() const {return wall() >= duration_;}
  void save(bool interrupted)
  {
    const bool complete = done() && !interrupted;
    Json result = {{"scope", "Read-only startup pose/covariance/particle evidence; no accuracy or mission claim"},
      {"source_identity", identity_}, {"use_sim_time", true}, {"publishes_or_controls", false},
      {"collection_completed", complete}, {"wall_duration_sec", wall()},
      {"initialpose_messages", initials_}, {"amcl_messages", amcls_},
      {"cloud_messages", clouds_}, {"rows_overflow", overflow_},
      {"invalid_events", invalid_},
      {"recording_only_pass", complete && amcls_ > 0 && clouds_ > 0 && overflow_ == 0 && invalid_ == 0},
      {"events", rows_}};
    std::ofstream out(output_);
    out << result.dump(2) << '\n';
    if (!out) {throw std::runtime_error("Could not save startup evidence");}
  }

private:
  static int64_t stamp(const std_msgs::msg::Header & h)
  {return static_cast<int64_t>(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;}
  static double yaw(const geometry_msgs::msg::Quaternion & q)
  {return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));}
  void append(Json value)
  {
    value["arrival_wall_sec"] = wall();
    value["arrival_clock_ns"] = now().nanoseconds();
    if (rows_.size() < 10000) {rows_.push_back(std::move(value));} else {++overflow_;}
  }
  void pose(const Pose & p, const std::string & kind)
  {
    if (kind == "initialpose") {++initials_;} else {++amcls_;}
    const auto & q = p.pose.pose.orientation;
    const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    const bool valid = stamp(p.header) > 0 && p.header.stamp.nanosec < 1000000000 &&
      p.header.frame_id == "map" && std::isfinite(p.pose.pose.position.x) &&
      std::isfinite(p.pose.pose.position.y) && std::isfinite(norm) &&
      std::abs(norm - 1.0) < 1e-6 && std::all_of(
      p.pose.covariance.begin(), p.pose.covariance.end(), [](double x) {return std::isfinite(x);});
    if (!valid) {++invalid_;}
    append({{"kind", kind}, {"source_ns", stamp(p.header)}, {"frame", p.header.frame_id},
      {"header_semantics", kind == "initialpose" ? "initializer_publication_time" : "AMCL_laser_source_time"},
      {"valid", valid},
      {"xy_yaw", {p.pose.pose.position.x, p.pose.pose.position.y, yaw(p.pose.pose.orientation)}},
      {"covariance", p.pose.covariance}});
  }
  void particles(const Cloud & c)
  {
    ++clouds_;
    Json row = {{"kind", "cloud"}, {"source_ns", stamp(c.header)},
      {"header_semantics", "particle_cloud_publication_time_not_scan_source"},
      {"frame", c.header.frame_id}, {"count", c.particles.size()}};
    if (c.particles.empty() || c.particles.size() > 100000) {
      ++invalid_; row["valid"] = false; append(std::move(row)); return;
    }
    double weight = 0, x = 0, y = 0, sine = 0, cosine = 0;
    bool valid = stamp(c.header) > 0 && c.header.stamp.nanosec < 1000000000 &&
      c.header.frame_id == "map";
    for (const auto & p : c.particles) {
      const auto angle = yaw(p.pose.orientation);
      const auto & q = p.pose.orientation;
      const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      valid &= std::isfinite(p.weight) && p.weight >= 0 &&
        std::isfinite(p.pose.position.x) && std::isfinite(p.pose.position.y) &&
        std::isfinite(angle) && std::isfinite(norm) && std::abs(norm - 1.0) < 1e-6;
      weight += p.weight; x += p.weight * p.pose.position.x; y += p.weight * p.pose.position.y;
      sine += p.weight * std::sin(angle); cosine += p.weight * std::cos(angle);
    }
    valid &= std::isfinite(weight) && weight > 0;
    row["valid"] = valid;
    if (!valid) {++invalid_;}
    if (valid) {
      x /= weight; y /= weight;
      const double mean_yaw = std::atan2(sine, cosine);
      double xx = 0, yy = 0, aa = 0;
      Json first = Json::array();
      for (const auto & p : c.particles) {
        const auto angle = yaw(p.pose.orientation);
        const auto delta = std::atan2(std::sin(angle - mean_yaw), std::cos(angle - mean_yaw));
        xx += p.weight * std::pow(p.pose.position.x - x, 2);
        yy += p.weight * std::pow(p.pose.position.y - y, 2);
        aa += p.weight * delta * delta;
        if (clouds_ <= 5) {
          first.push_back({p.pose.position.x, p.pose.position.y, angle, p.weight});
        }
      }
      row["weighted_mean_xy_yaw"] = {x, y, mean_yaw};
      row["weighted_variance_xy_yaw"] = {xx / weight, yy / weight, aa / weight};
      row["weight_sum"] = weight;
      if (clouds_ <= 5) {row["particles_xy_yaw_weight"] = std::move(first);}
    }
    append(std::move(row));
  }
  Clock::time_point began_;
  std::string output_, identity_;
  double duration_;
  std::size_t initials_ = 0, amcls_ = 0, clouds_ = 0, overflow_ = 0, invalid_ = 0;
  Json rows_ = Json::array();
  rclcpp::Subscription<Pose>::SharedPtr amcl_, initial_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<StartupProbe>();
    while (rclcpp::ok() && !node->done()) {
      rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    node->save(!rclcpp::ok());
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n'; result = 1;
  }
  rclcpp::shutdown();
  return result;
}
