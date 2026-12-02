// Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
// Explicit simulator cancellation only. ACK never proves terminal state or stop.
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "action_msgs/srv/cancel_goal.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "cancel_action.hpp"
int main(int argc, char ** argv)
{
  if (::setenv("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4", 1) != 0) {return 2;}
  rclcpp::init(argc, argv);
  int rc = 1;
  try {
    auto node = std::make_shared<rclcpp::Node>("validation_cancel_calibration");
    const bool ack = node->declare_parameter<bool>("acknowledge_simulation", false);
    const auto action = node->declare_parameter<std::string>("action", "backup");
    const char * service = calibration_cancel_service(action);
    if (!service) {throw std::runtime_error("Action must be exactly backup or spin");}
    const auto output = node->declare_parameter<std::string>("output_path", "");
    if (!ack || !node->get_parameter("use_sim_time").as_bool() || output.empty() || (std::filesystem::exists(output) || std::filesystem::exists(output + ".tmp"))) {throw std::runtime_error("Require explicit simulation ACK/use_sim_time/new output_path");}
    const auto start = std::chrono::steady_clock::now();
    using Service = action_msgs::srv::CancelGoal;
    auto client = node->create_client<Service>(service);
    nlohmann::json record = {{"scope", "Calibration cancel ACK only; parent owns timeout/terminal/zero/worker reaping"}, {"use_sim_time", true}, {"action", action}, {"service", service}, {"acknowledged", false}, {"terminal_verified", false}, {"stop_verified", false}, {"service_timeout_wall_sec", 2}, {"response_timeout_wall_sec", 2}};
    if (!client->wait_for_service(std::chrono::seconds(2))) {record["reason"] = "service_unavailable";} else {
      auto future = client->async_send_request(std::make_shared<Service::Request>());
      if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(2)) != rclcpp::FutureReturnCode::SUCCESS) {client->remove_pending_request(future);record["reason"] = "response_timeout_or_interruption";} else {
        const auto response = future.get();
        record["return_code"] = response->return_code;
        record["acknowledged"] = response->return_code == Service::Response::ERROR_NONE;
        record["goals_canceling_count"] = response->goals_canceling.size();
        record["goals_canceling"] = nlohmann::json::array();
        for (const auto & goal : response->goals_canceling) {record["goals_canceling"].push_back({{"uuid", goal.goal_id.uuid}, {"stamp_sec", goal.stamp.sec}, {"stamp_nanosec", goal.stamp.nanosec}});}
        record["active_goal_cancellation_acknowledged"] = record["acknowledged"].get<bool>() && !response->goals_canceling.empty();
        rc = record["acknowledged"].get<bool>() ? 0 : 1;
      }
    }
    record["wall_sec"] = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::ofstream file(output + ".tmp");file << record.dump(2) << '\n';file.close();if (!file) {throw std::runtime_error("Cannot write cancellation evidence");}
    std::filesystem::rename(output + ".tmp", output);
  } catch (const std::exception & e) {rc = 1;std::cerr << e.what() << '\n';}
  rclcpp::shutdown();return rc;
}
