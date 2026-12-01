// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Validation-only Trigger client. An acknowledgement is not proof of stopping.
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <fcntl.h>
#include <unistd.h>

#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
using Trigger = std_srvs::srv::Trigger;
constexpr const char * kCancelService = "/search/cancel";
volatile std::sig_atomic_t interrupted = 0;

void request_stop(int) {interrupted = 1;}

rclcpp::NodeOptions client_options()
{
  auto options = rclcpp::NodeOptions().enable_rosout(false).
    start_parameter_services(false).start_parameter_event_publisher(false);
  options.parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  return options;
}

class CancelMission : public rclcpp::Node
{
public:
  explicit CancelMission(Steady::time_point started)
  : Node("validation_cancel_mission", client_options()), started_(started)
  {
    if (!get_parameter("use_sim_time").as_bool() ||
      !declare_parameter<bool>("acknowledge_validation", false))
    {
      throw std::runtime_error("Require use_sim_time:=true and acknowledge_validation:=true");
    }
    output_ = declare_parameter<std::string>("output_path", "");
    identity_ = declare_parameter<std::string>("source_identity", "");
    timeout_ = declare_parameter<double>("wall_timeout_sec", 5.0);
    if (identity_.size() != 64 || !std::all_of(identity_.begin(), identity_.end(),
      [](char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');}))
    {
      throw std::runtime_error("Require a 64 lowercase hex production source_identity");
    }
    if (!std::isfinite(timeout_) || timeout_ <= 0 || timeout_ > 10) {
      throw std::runtime_error("wall_timeout_sec must be finite and in (0, 10]");
    }
    if (output_.empty() || std::filesystem::exists(output_)) {
      throw std::runtime_error("Require a new nonempty output_path; preserve previous evidence");
    }
    const auto parent = std::filesystem::path(output_).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    // Reserve the evidence path before any request. A second instance using
    // this path cannot issue another cancellation or overwrite the first run.
    temporary_ = output_ + ".tmp";
    output_fd_ = open(temporary_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    if (output_fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "Reserve new output_path.tmp");
    }
    result_ = {{"schema_version", 1}, {"tool", "validation_cancel_mission"},
      {"tool_source_sha256", CANCEL_CLIENT_SOURCE_SHA}, {"source_identity", identity_},
      {"production_identity_verified_by_service", false}, {"service", kCancelService},
      {"use_sim_time", true}, {"acknowledge_validation", true},
      {"wall_timeout_sec", timeout_}, {"request_sent", false},
      {"response_received", false}, {"goal_terminal_verified", false},
      {"stop_verified", false}, {"scope", "cancellation_request_acknowledgement_only"}};
    result_["started"] = timestamp();
    try {
      client_ = create_client<Trigger>(kCancelService);
      if (std::string(client_->get_service_name()) != kCancelService) {
        throw std::runtime_error("Remapping the fixed /search/cancel service is forbidden");
      }
    } catch (const std::exception & error) {
      initialization_error_ = error.what();
    }
  }

  ~CancelMission() override
  {
    if (output_fd_ >= 0) {(void)close(output_fd_);}
  }

  bool finished() const {return finished_;}
  int exit_code() const {return exit_code_;}

  void poll()
  {
    if (finished_) {return;}
    if (!initialization_error_.empty()) {finish("client_initialization_error", 2); return;}
    if (interrupted || !rclcpp::ok()) {finish("interrupted", 130); return;}
    if (wall_elapsed() >= timeout_) {finish("wall_timeout", 2); return;}
    const auto sim = now().nanoseconds();
    if (sim > 0 && first_clock_ == 0) {
      first_clock_ = sim;
      last_progress_ = Steady::now();
    }
    if (last_clock_ > 0 && sim < last_clock_) {finish("simulation_clock_rewound", 2); return;}
    if (sim > last_clock_ && sim > 0) {
      if (last_clock_ > 0) {++clock_progressions_;}
      last_progress_ = Steady::now();
      if (clock_samples_.size() < 2000) {clock_samples_.push_back(timestamp());}
    }
    last_clock_ = sim;
    if (first_clock_ > 0 &&
      std::chrono::duration<double>(Steady::now() - last_progress_).count() >= 1.0)
    {
      finish("simulation_clock_stalled", 2); return;
    }
    if (pending_.valid()) {
      if (pending_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {return;}
      Trigger::Response::SharedPtr response;
      try {
        response = pending_.get();
      } catch (const std::exception & error) {
        result_["response_exception"] = error.what();
        finish("response_exception", 2);
        return;
      }
      result_["response_received"] = static_cast<bool>(response);
      result_["response"] = timestamp();
      if (!response) {finish("empty_response", 2); return;}
      result_["response"]["success"] = response->success;
      result_["response"]["message"] = response->message;
      finish(response->success ? "acknowledged" : "rejected", response->success ? 0 : 1);
      return;
    }
    if (first_clock_ <= 0 || clock_progressions_ < 2 ||
      std::chrono::duration<double>(Steady::now() - last_progress_).count() > 0.5)
    {
      return;
    }
    const auto providers = count_services(kCancelService);
    result_["last_service_provider_count"] = providers;
    if (!client_->service_is_ready() || providers == 0) {return;}
    if (providers != 1) {finish("ambiguous_service_providers", 2); return;}
    result_["request"] = timestamp();
    result_["service_provider_count_at_request"] = providers;
    try {
      auto request = client_->async_send_request(std::make_shared<Trigger::Request>());
      result_["request_sent"] = true;
      result_["request_id"] = request.request_id;
      pending_ = request.future.share();
    } catch (const std::exception & error) {
      result_["request_exception"] = error.what();
      finish("request_exception", 2);
    }
  }

private:
  double wall_elapsed() const
  {
    return std::chrono::duration<double>(Steady::now() - started_).count();
  }

  Json timestamp() const
  {
    return {{"wall_elapsed_sec", wall_elapsed()}, {"sim_ns", now().nanoseconds()},
      {"wall_epoch_ns", std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count()}};
  }

  void finish(const std::string & outcome, int code)
  {
    if (finished_) {return;}
    finished_ = true;
    exit_code_ = code;
    result_["outcome"] = outcome;
    result_["exit_code"] = code;
    result_["ended"] = timestamp();
    result_["clock_progressions"] = clock_progressions_;
    result_["clock_samples"] = clock_samples_;
    if (!initialization_error_.empty()) {result_["initialization_error"] = initialization_error_;}
    const std::string bytes = result_.dump(2) + "\n";
    std::size_t offset = 0;
    while (offset < bytes.size()) {
      const auto written = write(output_fd_, bytes.data() + offset, bytes.size() - offset);
      if (written < 0 && errno == EINTR) {continue;}
      if (written <= 0) {throw std::runtime_error("Cannot write cancellation evidence");}
      offset += static_cast<std::size_t>(written);
    }
    if (close(output_fd_) != 0) {
      output_fd_ = -1;
      throw std::runtime_error("Cannot close cancellation evidence");
    }
    output_fd_ = -1;
    // Hard-link publication is atomic and never replaces an existing result.
    if (link(temporary_.c_str(), output_.c_str()) != 0) {
      throw std::system_error(errno, std::generic_category(), "Publish new cancellation evidence");
    }
    if (unlink(temporary_.c_str()) != 0) {
      throw std::system_error(errno, std::generic_category(), "Remove evidence reservation");
    }
    std::cout << outcome << ": cancellation acknowledgement only; stop and action termination "
      "require independent observation. Evidence: " << output_ << std::endl;
  }

  Steady::time_point started_, last_progress_{};
  std::string output_, temporary_, identity_, initialization_error_;
  double timeout_ = 5;
  int output_fd_ = -1, exit_code_ = 2;
  bool finished_ = false;
  int64_t first_clock_ = 0, last_clock_ = 0;
  std::size_t clock_progressions_ = 0;
  Json result_, clock_samples_ = Json::array();
  rclcpp::Client<Trigger>::SharedPtr client_;
  std::shared_future<Trigger::Response::SharedPtr> pending_;
};
}  // namespace

int main(int argc, char ** argv)
{
  const auto started = Steady::now();
  try {
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    auto client = std::make_shared<CancelMission>(started);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(client);
    while (!client->finished()) {
      executor.spin_some(std::chrono::milliseconds(5));
      client->poll();
      if (!client->finished()) {std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    }
    const int code = client->exit_code();
    executor.remove_node(client);
    client.reset();
    rclcpp::shutdown();
    return code;
  } catch (const std::exception & error) {
    std::cerr << "Cancellation client error: " << error.what() << std::endl;
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 2;
  }
}
