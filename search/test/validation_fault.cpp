// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Explicit validation fixture only. Copies a legitimate AMCL pose and changes
// covariance, never initial pose, TF, person points, navigation goals or truth.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "search/perception.hpp"

namespace
{
using Json = nlohmann::json;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Steady = std::chrono::steady_clock;

double elapsed(Steady::time_point since)
{
  return std::chrono::duration<double>(Steady::now() - since).count();
}

bool valid_legitimate_pose(const Pose & pose)
{
  const auto & p = pose.pose.pose.position;
  const auto & q = pose.pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (pose.header.frame_id != "map" || search_perception::stamp_ns(pose.header.stamp) <= 0 ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(norm) || std::abs(norm - 1.0) > 0.01)
  {return false;}
  for (double value : pose.pose.covariance) {
    if (!std::isfinite(value)) {return false;}
  }
  for (size_t index : {0, 7, 35}) {
    if (pose.pose.covariance[index] < -1e-9) {return false;}
  }
  return pose.pose.covariance[0] <= 0.25 && pose.pose.covariance[7] <= 0.25 &&
         pose.pose.covariance[35] <= 0.12;
}

Json pose_json(const Pose & pose)
{
  const auto & p = pose.pose.pose.position;
  const auto & q = pose.pose.pose.orientation;
  return {{"source_ns", search_perception::stamp_ns(pose.header.stamp)},
    {"frame", pose.header.frame_id}, {"position", {p.x, p.y, p.z}},
    {"orientation_xyzw", {q.x, q.y, q.z, q.w}}, {"covariance", pose.pose.covariance}};
}

void emit(const std::string & path, const Json & result)
{
  if (!path.empty()) {
    const auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    std::ofstream output(path + ".tmp");
    output << result.dump(2) << '\n'; output.close();
    if (!output) {throw std::runtime_error("Cannot write validation fixture result");}
    std::filesystem::rename(path + ".tmp", path);
  }
  std::cout << result.dump(2) << std::endl;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto began = Steady::now();
  std::string output;
  Json result = {{"schema_version", 1}, {"validation_only", true},
    {"status", "fixture_failed"}, {"motion_goals_sent", false}, {"truth_used", false},
    {"initial_pose_published", false}, {"messages_published", 0}};
  int exit_code = 2;
  try {
    auto node = rclcpp::Node::make_shared("validation_fault");
    if (!node->get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("validation_fault requires use_sim_time:=true");
    }
    const auto mode = node->declare_parameter<std::string>("mode", "");
    const bool acknowledged = node->declare_parameter<bool>("acknowledge_validation", false);
    const double duration = node->declare_parameter<double>(
      "duration_wall_sec", std::numeric_limits<double>::quiet_NaN());
    const auto topic = node->declare_parameter<std::string>("amcl_topic", "/amcl_pose");
    const auto source_node = node->declare_parameter<std::string>("amcl_source_node", "amcl");
    const auto identity = node->declare_parameter<std::string>("source_identity", "unrecorded");
    const auto requested_output = node->declare_parameter<std::string>("output_path", "");
    if (!requested_output.empty() && std::filesystem::exists(requested_output)) {
      throw std::runtime_error("output_path already exists; preserve prior evidence");
    }
    output = requested_output;
    if (!acknowledged || mode != "uncertain_localization" || !std::isfinite(duration) ||
      duration < 0.1 || duration > 10 || topic.empty() || source_node.empty())
    {
      throw std::runtime_error(
              "Require acknowledge_validation:=true, mode:=uncertain_localization and explicit duration_wall_sec in [0.1,10]");
    }
    result["mode"] = mode; result["acknowledge_validation"] = acknowledged;
    result["use_sim_time"] = true; result["source_identity"] = identity;
    result["amcl_topic"] = topic; result["amcl_source_node"] = source_node;
    result["requested_publish_wall_sec"] = duration;
    result["acquisition_wall_limit_sec"] = 15;
    std::optional<Pose> candidate;
    std::array<uint8_t, RMW_GID_STORAGE_SIZE> candidate_gid{};
    auto subscription = node->create_subscription<Pose>(topic,
        rclcpp::QoS(10).reliable().transient_local(),
        [&candidate, &candidate_gid](Pose::ConstSharedPtr pose, const rclcpp::MessageInfo & info) {
          if (valid_legitimate_pose(*pose)) {
            candidate = *pose;
            std::copy_n(info.get_rmw_message_info().publisher_gid.data,
              candidate_gid.size(), candidate_gid.begin());
          }
        });
    int64_t first_clock = 0;
    bool progressing = false, publisher_verified = false, acquired = false;
    Json publishers = Json::array();
    rclcpp::WallRate rate(20);
    while (rclcpp::ok() && elapsed(began) < 15) {
      rclcpp::spin_some(node);
      const auto now = node->now().nanoseconds();
      if (now > 0 && first_clock == 0) {first_clock = now;}
      progressing = first_clock > 0 && now - first_clock >= 100000000LL;
      publishers = Json::array(); publisher_verified = false;
      for (const auto & endpoint : node->get_publishers_info_by_topic(topic)) {
        publishers.push_back({{"node", endpoint.node_name()},
            {"namespace", endpoint.node_namespace()}, {"type", endpoint.topic_type()}});
        if (endpoint.node_name() == source_node &&
          endpoint.topic_type() == "geometry_msgs/msg/PoseWithCovarianceStamped" && candidate &&
          std::equal(endpoint.endpoint_gid().begin(), endpoint.endpoint_gid().end(),
          candidate_gid.begin()))
        {publisher_verified = true;}
      }
      if (candidate && progressing && publisher_verified) {
        const auto source = search_perception::stamp_ns(candidate->header.stamp);
        const double age = (now - source) * 1e-9;
        if (age >= -0.1 && age <= 60) {acquired = true; break;}
      }
      rate.sleep();
    }
    result["source_publishers_before_injection"] = publishers;
    result["clock_progression_verified"] = progressing;
    result["legitimate_amcl_publisher_verified"] = publisher_verified;
    result["acquisition_wall_sec"] = elapsed(began);
    if (!rclcpp::ok() || !acquired || !candidate) {
      throw std::runtime_error(
        "No finite fresh legitimate AMCL pose and progressing clock within 15 wall seconds");
    }
    const Pose baseline = *candidate;
    result["baseline_legitimate_pose"] = pose_json(baseline);
    // Drop this subscriber BEFORE publishing, so neither a self echo nor a
    // copied injected sample can be mistaken for the legitimate source.
    subscription.reset();
    auto publisher = node->create_publisher<Pose>(topic,
        rclcpp::QoS(1).reliable().transient_local());
    const auto discovery = Steady::now();
    while (rclcpp::ok() && publisher->get_subscription_count() == 0 && elapsed(discovery) < 3) {
      rclcpp::spin_some(node); rate.sleep();
    }
    if (!rclcpp::ok() || publisher->get_subscription_count() == 0) {
      throw std::runtime_error(
        "No external subscriber for fault injection within bounded discovery");
    }
    result["external_subscribers_at_start"] = publisher->get_subscription_count();
    const auto publishing = Steady::now();
    size_t count = 0;
    int64_t first_source = 0, last_source = 0;
    while (rclcpp::ok() && elapsed(publishing) < duration) {
      rclcpp::spin_some(node);
      Pose fault = baseline;
      fault.header.stamp = node->now();
      const auto source = search_perception::stamp_ns(fault.header.stamp);
      if (source <= 0) {throw std::runtime_error("Simulation clock lost during fixture");}
      fault.pose.covariance.fill(0);
      fault.pose.covariance[0] = fault.pose.covariance[7] = fault.pose.covariance[35] = 100;
      publisher->publish(fault);
      if (count++ == 0) {first_source = source;}
      last_source = source;
      // Preserve partial injection evidence even if clock/context loss throws
      // before the normal end-of-fixture summary.
      result["messages_published"] = count;
      result["first_injected_source_ns"] = first_source;
      result["last_injected_source_ns"] = last_source;
      rate.sleep();
    }
    result["publish_wall_sec"] = elapsed(publishing);
    result["messages_published"] = count;
    result["first_injected_source_ns"] = first_source;
    result["last_injected_source_ns"] = last_source;
    result["injected_covariance_diagonal"] = {100, 100, 100};
    publisher.reset();
    result["owned_publisher_released"] = true;
    result["status"] = rclcpp::ok() && count > 0 ? "fault_injected" : "fixture_cancelled";
    result["interpretation"] =
      "Fixture injection only; mission failure, stopped odometry and external cleanup must be verified separately.";
    result["wall_sec"] = elapsed(began);
    emit(output, result);
    exit_code = result["status"] == "fault_injected" ? 0 : 1;
  } catch (const std::exception & error) {
    result["reason"] = error.what(); result["wall_sec"] = elapsed(began);
    std::cerr << "validation_fault: " << error.what() << std::endl;
    try {
      emit(output, result);
    } catch (const std::exception & write_error) {
      std::cerr << write_error.what() << std::endl;
    }
  }
  rclcpp::shutdown();
  return exit_code;
}
