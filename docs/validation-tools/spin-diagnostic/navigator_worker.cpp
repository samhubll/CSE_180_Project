// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// One MRTP action per owned process. The parent enforces the wall watchdog,
// independently cancels outstanding Nav2 goals, and reaps this process.
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "navigation/navigation.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "backup_parameters.hpp"

namespace
{
using Steady = std::chrono::steady_clock;

void write_result(const std::string & path, const nlohmann::json & result)
{
  const std::string temporary = path + ".tmp";
  std::ofstream output(temporary, std::ios::trunc);
  if (!output) {
    throw std::runtime_error("Cannot write action result " + path);
  }
  output << result.dump(2) << '\n';
  output.close();
  if (!output) {
    throw std::runtime_error("Cannot finish action result " + path);
  }
  std::filesystem::rename(temporary, path);
}

const char * result_name(rclcpp_action::ResultCode result)
{
  switch (result) {
    case rclcpp_action::ResultCode::SUCCEEDED: return "success";
    case rclcpp_action::ResultCode::ABORTED: return "aborted";
    case rclcpp_action::ResultCode::CANCELED: return "canceled";
    default: return "unknown";
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  // In this course Docker setup, newly spawned workers discovered /clock but
  // received no samples with the default Fast DDS transports. Repeated tests
  // under the real search parent received clock data with UDPv4 instead.
  // Configure only this process, before ROS creates its DDS participant.
  if (::setenv("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4", 1) != 0) {
    std::cerr << "Cannot configure Navigator worker UDPv4 transport" << std::endl;
    return 2;
  }
  rclcpp::init(argc, argv);
  std::unique_ptr<Navigator> navigator;
  std::string output_path;
  nlohmann::json record = {{"status", "error"}, {"accepted", false},
    {"requested_fastdds_builtin_transports", "UDPv4"}};
  const auto wall_started = Steady::now();
  bool task_finished = false;
  int exit_code = 2;
  try {
    navigator = std::make_unique<Navigator>(false, false);
    if (!navigator->get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("navigator_worker requires use_sim_time:=true");
    }
    const auto mode = navigator->declare_parameter<std::string>("mode", "");
    output_path = navigator->declare_parameter<std::string>("output_path", "");
    const double unset = std::numeric_limits<double>::quiet_NaN();
    const auto x = navigator->declare_parameter<double>("x", unset);
    const auto y = navigator->declare_parameter<double>("y", unset);
    const auto yaw = navigator->declare_parameter<double>("yaw", unset);
    const auto angle = navigator->declare_parameter<double>("angle", unset);
    const auto backup_dist = navigator->declare_parameter<double>("backup_dist", unset);
    const auto backup_speed = navigator->declare_parameter<double>("backup_speed", unset);
    if (output_path.empty() || (mode != "navigate" && mode != "spin" && mode != "backup")) {
      throw std::runtime_error("Require output_path and mode=navigate|spin|backup");
    }
    if ((mode == "navigate" &&
      (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw))) ||
      (mode == "spin" && (!std::isfinite(angle) || std::abs(angle) > 6.283185307179586)) ||
      (mode == "backup" && !valid_backup_goal(backup_dist, backup_speed)))
    {
      throw std::runtime_error("Require finite goal coordinates or bounded spin angle");
    }
    record["mode"] = mode;
    if (mode == "backup") {
      record["backup_goal"] = {{"distance_m", backup_dist}, {"speed_m_s", backup_speed}};
    }
    record["status"] = "starting";
    write_result(output_path, record);
    // Receive /clock on Navigator itself, before timestamping its first goal.
    // No external executor owns this node; MRTP spins it internally below.
    const auto clock_began = Steady::now();
    const auto clock_deadline = clock_began + std::chrono::seconds(10);
    auto clock_updated = clock_began;
    int64_t last_clock = 0;
    unsigned progressions = 0, rewinds = 0;
    double first_positive_wall = -1;
    {
      // Reuse one executor during startup instead of adding/removing this node
      // through a temporary executor every 10 ms. Remove it before MRTP takes
      // executor ownership inside its action methods.
      rclcpp::executors::SingleThreadedExecutor startup_executor;
      startup_executor.add_node(navigator->get_node_base_interface());
      while (rclcpp::ok() && Steady::now() < clock_deadline) {
        startup_executor.spin_some();
        const auto source = navigator->now().nanoseconds();
        if (source > last_clock) {
          if (last_clock > 0) {++progressions;}
          if (first_positive_wall < 0) {
            first_positive_wall = std::chrono::duration<double>(Steady::now() - clock_began).
              count();
          }
          clock_updated = Steady::now();
        } else if (source < last_clock) {++rewinds;}
        last_clock = source;
        const double discovery_wall = std::chrono::duration<double>(Steady::now() - clock_began).
          count();
        if (rewinds > 0 || (progressions >= 2 && discovery_wall >= 3.0)) {break;}
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      startup_executor.remove_node(navigator->get_node_base_interface());
    }
    const double clock_age = std::chrono::duration<double>(Steady::now() - clock_updated).count();
    const bool ros_clock = navigator->get_clock()->get_clock_type() == RCL_ROS_TIME &&
      navigator->get_clock()->ros_time_is_active();
    record["clock_startup"] = {{"wall_sec",
      std::chrono::duration<double>(Steady::now() - clock_began).count()},
      {"first_positive_wall_sec", first_positive_wall}, {"last_source_ns", last_clock},
      {"progressions", progressions}, {"rewinds", rewinds}, {"last_update_age_wall_sec", clock_age},
      {"minimum_discovery_wall_sec", 3.0},
      {"publisher_count", navigator->count_publishers("/clock")},
      {"clock_type", navigator->get_clock()->get_clock_type()},
      {"ros_time_active", navigator->get_clock()->ros_time_is_active()},
      {"dedicated_clock_thread", navigator->get_node_options().use_clock_thread()}};
    if (!rclcpp::ok() || !ros_clock || last_clock <= 0 || progressions < 2 ||
      rewinds > 0 || clock_age > 0.5)
    {
      throw std::runtime_error("No fresh progressing simulated clock before action");
    }
    // Clock discovery may finish before all action response endpoints match.
    // Retain the startup evidence before entering MRTP's unbounded send wait.
    record["status"] = "awaiting_goal_response";
    write_result(output_path, record);
    const auto sim_started = navigator->now().nanoseconds();
    record["sim_started_ns"] = sim_started;
    bool accepted;
    if (mode == "navigate") {
      auto target = std::make_shared<geometry_msgs::msg::Pose>();
      target->position.x = x;
      target->position.y = y;
      target->orientation.z = std::sin(yaw / 2);
      target->orientation.w = std::cos(yaw / 2);
      accepted = navigator->GoToPose(target);
    } else if (mode == "spin") {
      accepted = navigator->Spin(angle);
    } else {
      accepted = navigator->Backup(backup_dist, backup_speed);
    }
    record["accepted"] = accepted;
    if (!accepted) {
      record["status"] = "rejected";
      task_finished = true;
    } else {
      record["status"] = "running";
      write_result(output_path, record);
      while (rclcpp::ok() && !navigator->IsTaskComplete()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (!rclcpp::ok()) {
        record["status"] = "canceled";
      } else {
        record["status"] = result_name(navigator->GetResult());
        task_finished = true;
      }
    }
    record["sim_finished_ns"] = navigator->now().nanoseconds();
    record["simulated_sec"] = (record["sim_finished_ns"].get<int64_t>() - sim_started) * 1e-9;
    record["wall_sec"] = std::chrono::duration<double>(Steady::now() - wall_started).count();
    write_result(output_path, record);
    exit_code = record["status"] == "success" ? 0 : 1;
  } catch (const std::exception & error) {
    record["status"] = "error";
    record["reason"] = error.what();
    record["wall_sec"] = std::chrono::duration<double>(Steady::now() - wall_started).count();
    std::cerr << "navigator_worker: " << error.what() << '\n';
    if (!output_path.empty()) {
      try {
        write_result(output_path, record);
      } catch (const std::exception & write_error) {
        std::cerr << write_error.what() << '\n';
      }
    }
  }
  if (navigator && task_finished && rclcpp::ok()) {
    navigator.reset();
  } else {
    // Navigator::~Navigator() invokes CancelTask(), whose waits are unbounded.
    // On interrupted/exceptional paths the parent owns cancellation and reaps
    // us; leave this process-local allocation to the OS instead of hanging in
    // that destructor. No allocation survives the process.
    (void)navigator.release();
  }
  rclcpp::shutdown();
  return exit_code;
}
