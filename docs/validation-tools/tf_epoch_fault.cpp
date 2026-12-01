// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent search-only TF fault fixture. No goals, poses, people or truth.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void stop_requested(int signal) {interrupted = signal;}
int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000U ?
         int64_t(stamp.sec) * 1000000000LL + stamp.nanosec : -1;
}
double elapsed(Steady::time_point since)
{
  return std::chrono::duration<double>(Steady::now() - since).count();
}
std::string gid_text(const rclcpp::TopicEndpointInfo & endpoint)
{
  std::ostringstream result;
  for (auto value : endpoint.endpoint_gid()) {
    result << std::hex << std::setfill('0') << std::setw(2) << unsigned(value);
  }
  return result.str();
}
bool valid(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & p = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return !transform.header.frame_id.empty() && transform.header.frame_id.size() <= 128 &&
         !transform.child_frame_id.empty() && transform.child_frame_id.size() <= 128 &&
         transform.header.frame_id != transform.child_frame_id && stamp_ns(transform.header.stamp) > 0 &&
         std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(norm) && std::abs(norm - 1.0) <= 0.01;
}
Json transform_json(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & p = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  return {{"parent", transform.header.frame_id}, {"child", transform.child_frame_id},
    {"source_ns", stamp_ns(transform.header.stamp)}, {"xyz", {p.x, p.y, p.z}},
    {"quaternion_xyzw", {q.x, q.y, q.z, q.w}}};
}

class EpochFault : public rclcpp::Node
{
public:
  EpochFault() : Node("validation_tf_epoch_fault"), began_(Steady::now()), clock_wall_(began_)
  {
    const auto acknowledge = declare_parameter<bool>("acknowledge_validation", false);
    identity_ = declare_parameter<std::string>("source_identity", "");
    output_ = declare_parameter<std::string>("output_path", "");
    duration_ = declare_parameter<double>("duration_wall_sec", 60.0);
    if (!get_parameter("use_sim_time").as_bool() || !acknowledge || identity_.size() != 64 ||
      !std::all_of(identity_.begin(), identity_.end(), [](char c) {
        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');}) ||
      !std::isfinite(duration_) || duration_ < 10 || duration_ > 180 || output_.empty() ||
      std::filesystem::exists(output_) || std::filesystem::exists(output_ + ".tmp"))
    {throw std::runtime_error("Require sim time, acknowledgement, identity, NEW output, duration10..180");}
    const auto parent = std::filesystem::path(output_).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
      "/validation/epoch_tf", rclcpp::QoS(100).reliable().durability_volatile());
    tf_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).best_effort().durability_volatile(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        relay(*message, info);
      });
    status_ = create_subscription<std_msgs::msg::String>(
      "/search/mission_status", rclcpp::QoS(100).reliable().durability_volatile(),
      [this](std_msgs::msg::String::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        arm(message->data, info);
      });
    if (tf_->get_topic_name() != std::string("/tf") ||
      publisher_->get_topic_name() != std::string("/validation/epoch_tf") ||
      status_->get_topic_name() != std::string("/search/mission_status"))
    {throw std::runtime_error("Remapping the fixture's fixed topics is forbidden");}
    const int reserved = open((output_ + ".tmp").c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
    if (reserved < 0) {throw std::runtime_error("Cannot reserve new evidence output");}
    close(reserved);
    std::cout << "Relaying /tf to /validation/epoch_tf; waiting for a new actual completed view."
              << std::endl;
  }
  bool tick()
  {
    const auto source = now().nanoseconds();
    if (source > last_clock_) {++clock_progressions_; clock_wall_ = Steady::now();}
    if (source < last_clock_) {clock_error_ = "clock_rewound"; return false;}
    last_clock_ = source;
    clock_ready_ = clock_progressions_ >= 2 && source > 0 &&
      get_clock()->get_clock_type() == RCL_ROS_TIME && get_clock()->ros_time_is_active();
    if ((source == 0 && elapsed(began_) >= 10) || (source > 0 && elapsed(clock_wall_) >= 3)) {
      clock_error_ = "clock_missing_or_stalled"; return false;
    }
    return elapsed(began_) < duration_;
  }
  int finish(const std::string & failure = "")
  {
    const bool window_finished = injection_started_ && elapsed(injection_wall_) >= 2.0;
    const bool injected = changed_ > 0;
    const bool fixture_complete = injected && window_finished && restored_amcl_ > 0 &&
      interrupted == 0 && clock_error_.empty() && failure.empty();
    const std::string status = !failure.empty() ? "fixture_exception" :
      (!clock_error_.empty() ? clock_error_ :
      (interrupted != 0 ? (injected ? "interrupted_after_some_injection" : "stopped_before_injection") :
      (fixture_complete ? "injection_and_resume_observed" : "fixture_incomplete")));
    Json result = {{"schema_version", 1}, {"validation_only", true}, {"status", status},
      {"collector_source_sha256", TF_EPOCH_FAULT_SOURCE_SHA}, {"source_context_identity", identity_},
      {"use_sim_time", true}, {"acknowledge_validation", true}, {"truth_access", false},
      {"goals_sent", 0}, {"initial_poses_sent", 0}, {"handling_pass_claimed", false},
      {"input_topic", "/tf"}, {"output_topic", "/validation/epoch_tf"},
      {"output_qos", "RELIABLE/VOLATILE/depth100"}, {"injection_x_offset_m", 0.8},
      {"injection_window_wall_sec", 2.0}, {"planned_wall_sec", duration_},
      {"wall_sec", elapsed(began_)}, {"interruption_signal", static_cast<int>(interrupted)},
      {"clock_progressions", clock_progressions_}, {"last_clock_ns", last_clock_},
      {"armed", armed_}, {"arming_status", arming_status_}, {"arming_receipt", arm_time_},
      {"status_publisher", status_provider_}, {"amcl_publisher", amcl_provider_},
      {"injection_start", injection_start_}, {"input_messages", received_},
      {"ordinary_forwarded_messages", ordinary_}, {"mutated_transforms", changed_},
      {"injection_observed", injected}, {"injection_window_finished", window_finished},
      {"ordinary_messages_after_window", resumed_}, {"rejections", rejections_},
      {"restored_amcl_transforms", restored_amcl_}, {"first_restored_amcl", restored_sample_},
      {"failure_reason", failure},
      {"injected_samples", samples_}, {"sample_records_truncated", changed_ > samples_.size()},
      {"interpretation", "Fixture evidence only; independently verify epoch/home/view invalidation, track quarantine, action cancellation and fresh stopped motion."}};
    publisher_.reset();
    result["owned_relay_publisher_released"] = true;
    std::ofstream file(output_ + ".tmp"); file << result.dump(2) << '\n'; file.close();
    if (!file) {throw std::runtime_error("Cannot write fixture evidence");}
    std::filesystem::rename(output_ + ".tmp", output_);
    std::cout << status << ": " << changed_ << " changed transforms; " << output_ << std::endl;
    return fixture_complete ? 0 : 1;
  }
private:
  Json receipt() {return {{"sim_ns", now().nanoseconds()}, {"wall_sec", elapsed(began_)}};}
  bool verified(const std::string & topic, const std::string & node,
    const rclcpp::MessageInfo & info, bool sole, Json & proof)
  {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (sole && endpoints.size() != 1) {return false;}
    for (const auto & endpoint : endpoints) {
      const std::string expected_type = topic == "/tf" ? "tf2_msgs/msg/TFMessage" : "std_msgs/msg/String";
      if (endpoint.node_name() == node && endpoint.node_namespace() == "/" &&
        endpoint.topic_type() == expected_type &&
        std::equal(endpoint.endpoint_gid().begin(), endpoint.endpoint_gid().end(),
        info.get_rmw_message_info().publisher_gid.data))
      {
        proof = {{"node", node}, {"namespace", endpoint.node_namespace()},
          {"gid", gid_text(endpoint)}, {"type", endpoint.topic_type()}, {"verified_at", receipt()}};
        return true;
      }
    }
    return false;
  }
  void arm(const std::string & text, const rclcpp::MessageInfo & info)
  {
    if (armed_ || !clock_ready_) {return;}
    if (text.size() > 4096) {++rejections_["oversize_status"]; return;}
    try {
      const auto status = Json::parse(text);
      if (!status.contains("views_completed") || !status["views_completed"].is_number_integer() ||
        !status.contains("heading") || !status["heading"].is_number_integer() ||
        status["views_completed"].get<int64_t>() < 1 || status["heading"].get<int64_t>() <= 0)
      {return;}
      const auto state = status.value("state", "");
      if (state != "turning" && state != "arrival_verification" && state != "settling" &&
        state != "collecting_views") {return;}
      if (!verified("/search/mission_status", "search", info, true, status_provider_)) {
        ++rejections_["unverified_or_ambiguous_status_publisher"]; return;
      }
      armed_ = true; arming_status_ = status; arm_time_ = receipt();
    } catch (const Json::exception &) {++rejections_["malformed_status"];}
  }
  void relay(const tf2_msgs::msg::TFMessage & message, const rclcpp::MessageInfo & info)
  {
    ++received_;
    if (!clock_ready_) {++rejections_["clock_not_ready"]; return;}
    if (message.transforms.empty() || message.transforms.size() > 128 ||
      !std::all_of(message.transforms.begin(), message.transforms.end(), valid))
    {++rejections_["invalid_transform_message"]; return;}
    auto forwarded = message;
    bool changed_message = false;
    for (std::size_t i = 0; i < forwarded.transforms.size(); ++i) {
      auto & transform = forwarded.transforms[i];
      if (!armed_ || transform.header.frame_id != "map" || transform.child_frame_id != "odom") {
        continue;
      }
      if (injection_started_ && elapsed(injection_wall_) >= 2.0) {
        if (verified("/tf", "amcl", info, false, amcl_provider_)) {
          ++restored_amcl_;
          if (restored_amcl_ == 1) {
            restored_sample_ = {{"transform", transform_json(transform)},
              {"receipt", receipt()}, {"publisher", amcl_provider_}};
          }
        }
        continue;
      }
      if (!verified("/tf", "amcl", info, false, amcl_provider_)) {
        ++rejections_["unverified_amcl_tf_publisher"]; continue;
      }
      if (!injection_started_) {
        injection_started_ = true; injection_wall_ = Steady::now(); injection_start_ = receipt();
      }
      transform.transform.translation.x += 0.8;
      if (!std::isfinite(transform.transform.translation.x) ||
        std::abs(transform.transform.translation.x - message.transforms[i].transform.translation.x - 0.8) > 1e-9)
      {transform = message.transforms[i]; ++rejections_["unrepresentable_offset"]; continue;}
      ++changed_; changed_message = true;
      if (samples_.size() < 200) {
        samples_.push_back({{"before", transform_json(message.transforms[i])},
          {"after", transform_json(transform)}, {"receipt", receipt()}, {"publisher", amcl_provider_}});
      }
    }
    publisher_->publish(forwarded);
    if (!changed_message) {
      ++ordinary_;
      if (injection_started_ && elapsed(injection_wall_) >= 2.0) {++resumed_;}
    }
  }
  double duration_ = 60;
  std::string identity_, output_, clock_error_;
  Steady::time_point began_, clock_wall_, injection_wall_;
  int64_t last_clock_ = 0;
  std::size_t clock_progressions_ = 0, received_ = 0, ordinary_ = 0, changed_ = 0, resumed_ = 0;
  std::size_t restored_amcl_ = 0;
  bool clock_ready_ = false, armed_ = false, injection_started_ = false;
  Json arming_status_, arm_time_, status_provider_, amcl_provider_, injection_start_, restored_sample_;
  Json samples_ = Json::array();
  std::map<std::string, std::size_t> rejections_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_requested); std::signal(SIGTERM, stop_requested);
  int result = 2;
  std::shared_ptr<EpochFault> fixture;
  try {
    fixture = std::make_shared<EpochFault>();
    rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(fixture);
    while (rclcpp::ok() && interrupted == 0 && fixture->tick()) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    result = fixture->finish(); executor.remove_node(fixture);
  } catch (const std::exception & error) {
    std::cerr << "tf_epoch_fault: " << error.what() << std::endl;
    if (fixture) {try {result = fixture->finish(error.what());} catch (const std::exception &) {}}
  }
  rclcpp::shutdown();
  return result;
}
