// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent observation only: no publishers, services, goals or Gazebo truth.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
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
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
constexpr std::size_t kMaximumSamples = 60000;
constexpr std::size_t kMaximumGoals = 4096;
constexpr int64_t kMaximumOdomAgeNs = 500000000LL;
constexpr int64_t kMaximumOdomGapNs = 300000000LL;

void request_stop(int) {interrupted = 1;}

int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {return -1;}
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

std::string uuid_text(const unique_identifier_msgs::msg::UUID & uuid)
{
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (const auto byte : uuid.uuid) {
    text << std::setw(2) << static_cast<unsigned>(byte);
  }
  return text.str();
}

const char * status_name(int status)
{
  switch (status) {
    case 0: return "UNKNOWN";
    case 1: return "ACCEPTED";
    case 2: return "EXECUTING";
    case 3: return "CANCELING";
    case 4: return "SUCCEEDED";
    case 5: return "CANCELED";
    case 6: return "ABORTED";
    default: return "MALFORMED";
  }
}

bool finite_twist(const geometry_msgs::msg::Twist & twist)
{
  return std::isfinite(twist.linear.x) && std::isfinite(twist.linear.y) &&
         std::isfinite(twist.linear.z) && std::isfinite(twist.angular.x) &&
         std::isfinite(twist.angular.y) && std::isfinite(twist.angular.z);
}

rclcpp::NodeOptions observer_options()
{
  auto options = rclcpp::NodeOptions().enable_rosout(false).
    start_parameter_services(false).start_parameter_event_publisher(false);
  options.parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  return options;
}

struct GoalRecord
{
  std::string action;
  int64_t goal_source_ns = 0;
  bool executing_observed = false;
  int last_status = 0;
  Json transitions = Json::array();
};

class StopActionCollector : public rclcpp::Node
{
public:
  StopActionCollector()
  : Node("stop_action_collector", observer_options()), started_(Steady::now())
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Collector requires use_sim_time:=true");
    }
    output_ = declare_parameter<std::string>("output_path", "");
    identity_ = declare_parameter<std::string>("source_identity", "");
    expected_action_ = declare_parameter<std::string>("expected_action", "");
    explicit_uuid_ = declare_parameter<std::string>("expected_goal_uuid", "");
    expected_terminal_ = declare_parameter<std::string>("expected_terminal", "canceled");
    expected_mission_ = declare_parameter<std::string>("expected_mission_status", "cancelled");
    duration_ = declare_parameter<double>("duration_wall_sec", 45.0);
    zero_duration_ = declare_parameter<double>("minimum_zero_sim_sec", 3.0);
    if (output_.empty() || std::filesystem::exists(output_) ||
      std::filesystem::exists(output_ + ".tmp"))
    {
      throw std::runtime_error("Require a new output_path; previous evidence is preserved");
    }
    if (identity_.size() != 64 || !std::all_of(identity_.begin(), identity_.end(),
      [](char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');}))
    {
      throw std::runtime_error("Require the production source_identity SHA256");
    }
    if ((expected_action_ != "navigate" && expected_action_ != "spin") ||
      (expected_terminal_ != "canceled" && expected_terminal_ != "succeeded" &&
      expected_terminal_ != "aborted") ||
      (expected_mission_ != "cancelled" && expected_mission_ != "failed" &&
      expected_mission_ != "completed") ||
      (!explicit_uuid_.empty() && (explicit_uuid_.size() != 32 ||
      !std::all_of(explicit_uuid_.begin(), explicit_uuid_.end(),
      [](char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');}))))
    {
      throw std::runtime_error("Invalid expected action, terminal, mission status or UUID");
    }
    if (!std::isfinite(duration_) || duration_ < 5 || duration_ > 600 ||
      !std::isfinite(zero_duration_) || zero_duration_ < 3 || zero_duration_ > 30)
    {
      throw std::runtime_error("Bound duration to 5..600 wall s and zero proof to 3..30 sim s");
    }
    const auto parent = std::filesystem::path(output_).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    const auto reliable = rclcpp::QoS(100).reliable().durability_volatile();
    navigate_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "/navigate_to_pose/_action/status", reliable,
      [this](const action_msgs::msg::GoalStatusArray & array) {status("navigate", array);});
    spin_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "/spin/_action/status", reliable,
      [this](const action_msgs::msg::GoalStatusArray & array) {status("spin", array);});
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS().keep_last(200).durability_volatile(),
      [this](const nav_msgs::msg::Odometry & message) {
        auto row = arrival();
        const auto & p = message.pose.pose;
        const auto & q = p.orientation;
        const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        row["source_ns"] = stamp_ns(message.header.stamp);
        row["frame"] = message.header.frame_id;
        row["child_frame"] = message.child_frame_id;
        row["position"] = {p.position.x, p.position.y, p.position.z};
        row["quaternion"] = {q.x, q.y, q.z, q.w};
        row["linear"] = {message.twist.twist.linear.x, message.twist.twist.linear.y,
          message.twist.twist.linear.z};
        row["angular"] = {message.twist.twist.angular.x, message.twist.twist.angular.y,
          message.twist.twist.angular.z};
        row["linear_speed"] = std::hypot(message.twist.twist.linear.x,
            message.twist.twist.linear.y);
        row["angular_speed"] = std::abs(message.twist.twist.angular.z);
        row["finite"] = finite_twist(message.twist.twist) &&
        std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
        std::isfinite(p.position.z) && std::isfinite(norm) && std::abs(norm - 1) < 0.01;
        append(odometry_, std::move(row));
      });
    cmd_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", reliable, [this](const geometry_msgs::msg::Twist & message) {
        auto row = arrival();
        row["linear"] = {message.linear.x, message.linear.y, message.linear.z};
        row["angular"] = {message.angular.x, message.angular.y, message.angular.z};
        row["linear_speed"] = std::hypot(message.linear.x, message.linear.y);
        row["angular_speed"] = std::abs(message.angular.z);
        row["finite"] = finite_twist(message);
        row["zero_command"] = finite_twist(message) &&
        std::abs(message.linear.x) <= 1e-6 && std::abs(message.linear.y) <= 1e-6 &&
        std::abs(message.linear.z) <= 1e-6 && std::abs(message.angular.x) <= 1e-6 &&
        std::abs(message.angular.y) <= 1e-6 && std::abs(message.angular.z) <= 1e-6;
        append(commands_, std::move(row));
      });
    mission_status_ = create_subscription<std_msgs::msg::String>(
      "/search/mission_status", reliable,
      [this](const std_msgs::msg::String & message) {mission(false, message.data);});
    mission_result_ = create_subscription<std_msgs::msg::String>(
      "/search/mission_result", reliable,
      [this](const std_msgs::msg::String & message) {mission(true, message.data);});
    initial_qos_ = graph_qos();
    std::cout << "Read-only collector armed for " << expected_action_ << "; observe an EXECUTING "
      "goal created after clock capture starts. Output: " << output_ << std::endl;
  }

  double duration() const {return duration_;}

  void sample_clock()
  {
    const auto sim = now().nanoseconds();
    if (sim > 0 && first_clock_ == 0) {
      first_clock_ = sim;
      std::cout << "Clock capture started at " << sim << " simulated ns" << std::endl;
    }
    if (last_clock_ > 0 && sim < last_clock_) {++clock_rewinds_;}
    if (sim > last_clock_) {++clock_progressions_; last_clock_progress_wall_ = Steady::now();}
    if (sim != last_clock_) {append(clocks_, arrival());}
    last_clock_ = sim;
    if (std::chrono::duration<double>(Steady::now() - last_qos_wall_).count() >= 1.0) {
      auto snapshot = arrival();
      snapshot["publishers"] = graph_qos();
      append(qos_history_, std::move(snapshot));
      last_qos_wall_ = Steady::now();
    }
  }

  bool write_result()
  {
    sample_clock();
    const auto sim = now().nanoseconds();
    Json goals = Json::object();
    std::size_t observed_nonterminal = 0;
    for (const auto & [key, goal] : goals_) {
      goals[key] = {{"action", goal.action}, {"goal_source_ns", goal.goal_source_ns},
        {"executing_observed", goal.executing_observed}, {"last_status", goal.last_status},
        {"transitions", goal.transitions}};
      if (goal.executing_observed && (goal.last_status < 4 || goal.last_status > 6)) {
        ++observed_nonterminal;
      }
    }
    const int wanted = expected_terminal_ == "succeeded" ? 4 :
      (expected_terminal_ == "canceled" ? 5 : 6);
    const auto found = goals_.find(expected_action_ + "/" + selected_uuid_);
    const bool goal_terminal = !selected_uuid_.empty() && found != goals_.end() &&
      found->second.executing_observed && found->second.last_status == wanted;
    int64_t zero_start = 0, zero_through = 0;
    double last_zero_arrival_wall = -1;
    std::size_t invalid_odom = 0, nonzero_odom = 0, odom_gaps = 0;
    for (const auto & row : odometry_) {
      const auto source = row["source_ns"].get<int64_t>();
      if (mission_terminal_ns_ <= 0 || source < mission_terminal_ns_ || source > sim) {continue;}
      const auto age_at_arrival = row["arrival_sim_ns"].get<int64_t>() - source;
      const bool valid = source > 0 && row["finite"].get<bool>() &&
        row["frame"] == "odom" &&
        (row["child_frame"] == "base_link" || row["child_frame"] == "base_footprint") &&
        age_at_arrival >= -100000000LL && age_at_arrival <= kMaximumOdomAgeNs;
      if (!valid) {++invalid_odom; zero_start = zero_through = 0; continue;}
      if (source <= zero_through) {continue;}
      if (row["linear_speed"].get<double>() > 0.02 ||
        row["angular_speed"].get<double>() > 0.03)
      {
        ++nonzero_odom; zero_start = zero_through = 0; continue;
      }
      if (zero_through > 0 && source - zero_through > kMaximumOdomGapNs) {
        ++odom_gaps; zero_start = 0;
      }
      if (zero_start == 0) {zero_start = source;}
      zero_through = source;
      last_zero_arrival_wall = row["arrival_wall_sec"].get<double>();
    }
    const double observed_zero = zero_start > 0 ? (zero_through - zero_start) * 1e-9 : 0;
    const bool zero_proof = zero_start >= mission_terminal_ns_ && mission_terminal_ns_ > 0 &&
      observed_zero >= zero_duration_ && zero_through <= sim &&
      sim - zero_through <= kMaximumOdomAgeNs && last_zero_arrival_wall >= 0 &&
      elapsed() - last_zero_arrival_wall <= 1.0;
    std::size_t post_terminal_commands = 0, nonzero_commands = 0, invalid_commands = 0;
    bool zero_command_near_terminal = false;
    for (const auto & row : commands_) {
      const auto received = row["arrival_sim_ns"].get<int64_t>();
      const bool finite = row["finite"].get<bool>();
      const bool zero = row["zero_command"].get<bool>();
      if (mission_terminal_ns_ > 0 && std::abs(received - mission_terminal_ns_) <= 250000000LL &&
        zero)
      {
        zero_command_near_terminal = true;
      }
      if (mission_terminal_ns_ > 0 && received >= mission_terminal_ns_) {
        ++post_terminal_commands;
        if (!finite) {++invalid_commands;} else if (!zero) {++nonzero_commands;}
      }
    }
    const bool mission_matches = mission_terminal_ns_ > 0 &&
      mission_terminal_status_ == expected_mission_ && result_identity_ == identity_;
    const bool clock_progress = first_clock_ > 0 && clock_progressions_ >= 2 &&
      sim > first_clock_ && clock_rewinds_ == 0 &&
      std::chrono::duration<double>(Steady::now() - last_clock_progress_wall_).count() <= 3.0;
    const auto own_publishers = get_node_graph_interface()->get_publisher_names_and_types_by_node(
      get_name(), get_namespace());
    const auto own_services = get_service_names_and_types_by_node(get_name(), get_namespace());
    const bool no_output_resources = own_publishers.empty() && own_services.empty();
    const bool pass = goal_terminal && mission_matches && zero_proof && clock_progress &&
      zero_command_near_terminal && nonzero_commands == 0 && invalid_commands == 0 &&
      observed_nonterminal == 0 && dropped_samples_ == 0 && no_output_resources;
    const bool observed_wrong_terminal = found != goals_.end() &&
      found->second.last_status >= 4 && found->second.last_status <= 6 && !goal_terminal;
    const bool contradiction = observed_wrong_terminal || nonzero_commands > 0 ||
      (mission_terminal_ns_ > 0 && !mission_matches) || clock_rewinds_ > 0;
    const std::string outcome = pass ? "PASS" : (contradiction ? "FAIL" : "UNVERIFIED");
    Json channels = Json::object();
    for (const auto & name : {"navigate", "spin"}) {
      channels[name] = {{"messages", status_counts_[name]},
        {"observation_status", status_counts_[name] ? "OBSERVED" : "UNVERIFIED"}};
    }
    Json result = {{"schema_version", 1}, {"read_only", true},
      {"publishers_observed_on_collector", own_publishers},
      {"services_observed_on_collector", own_services},
      {"no_output_resources_verified", no_output_resources}, {"goals_sent", 0},
      {"truth_access", false}, {"use_sim_time", true}, {"source_identity", identity_},
      {"collector_source_sha256", COLLECTOR_SOURCE_SHA}, {"wall_duration_sec", elapsed()},
      {"expected_action", expected_action_}, {"expected_terminal", expected_terminal_},
      {"expected_mission_status", expected_mission_}, {"explicit_goal_uuid", explicit_uuid_},
      {"selected_goal_uuid", selected_uuid_}, {"selected_goal_selection",
        "First newly EXECUTING expected-action goal after this capture's first ROS clock; UUID ownership requires the scenario's single-controller precondition."},
      {"goal_active_to_expected_terminal", goal_terminal},
      {"mission_terminal_matches", mission_matches},
      {"mission_terminal_sim_ns", mission_terminal_ns_},
      {"mission_terminal_status", mission_terminal_status_},
      {"continuous_zero_odom_after_terminal_sim_sec", observed_zero},
      {"zero_odom_start_ns", zero_start}, {"zero_odom_through_ns", zero_through},
      {"fresh_zero_odom_proof", zero_proof}, {"invalid_post_terminal_odom", invalid_odom},
      {"nonzero_post_terminal_odom", nonzero_odom}, {"post_terminal_odom_gaps", odom_gaps},
      {"zero_command_observed_within_250ms_of_terminal", zero_command_near_terminal},
      {"post_terminal_command_samples", post_terminal_commands},
      {"nonzero_post_terminal_commands", nonzero_commands},
      {"invalid_post_terminal_commands", invalid_commands},
      {"observed_executing_goals_without_terminal", observed_nonterminal},
      {"action_channels", channels}, {"first_clock_ns", first_clock_}, {"last_clock_ns", sim},
      {"clock_progressions", clock_progressions_}, {"clock_rewinds", clock_rewinds_},
      {"clock_last_progress_wall_age_sec",
        std::chrono::duration<double>(Steady::now() - last_clock_progress_wall_).count()},
      {"dropped_samples", dropped_samples_},
      {"criteria", {{"minimum_zero_sim_sec", zero_duration_}, {"max_odom_age_sim_sec", 0.5},
          {"max_odom_gap_sim_sec", 0.3}, {"max_linear_mps", 0.02}, {"max_angular_rps", 0.03},
          {"max_cmd_component", 1e-6}, {"max_final_odom_wall_age_sec", 1.0},
          {"max_samples_per_stream", kMaximumSamples}, {"max_goal_records", kMaximumGoals}}},
      {"initial_publisher_qos", initial_qos_}, {"final_publisher_qos", graph_qos()},
      {"publisher_qos_history", qos_history_},
      {"goal_records", goals}, {"raw_status_arrays", status_arrays_}, {"raw_odometry", odometry_},
      {"raw_commands", commands_}, {"raw_mission_status", mission_status_rows_},
      {"raw_mission_result", mission_result_rows_}, {"raw_clock_progress", clocks_},
      {"pass_expected_action_and_stop", pass}, {"status", outcome},
      {"interpretation",
        "Missing messages never prove absent goals. A PASS covers the selected observed action and post-terminal stop only; silent other action channels remain UNVERIFIED. This collector does not command or cancel the mission."}};
    std::ofstream file(output_ + ".tmp");
    file << result.dump(2) << '\n'; file.close();
    if (!file) {throw std::runtime_error("Cannot write collector evidence");}
    std::filesystem::rename(output_ + ".tmp", output_);
    std::cout << result["status"] << ": observed selected goal " << selected_uuid_ <<
      ", zero odom " <<
      observed_zero << " simulated s; " << output_ << std::endl;
    return pass;
  }

private:
  double elapsed() const {return std::chrono::duration<double>(Steady::now() - started_).count();}
  Json arrival()
  {
    return {{"arrival_sim_ns", now().nanoseconds()}, {"arrival_wall_sec", elapsed()}};
  }
  void append(Json & rows, Json row)
  {
    if (rows.size() < kMaximumSamples) {rows.push_back(std::move(row));} else {++dropped_samples_;}
  }

  void status(const std::string & action, const action_msgs::msg::GoalStatusArray & array)
  {
    ++status_counts_[action];
    auto record = arrival();
    record["action"] = action;
    // ROS 2 GoalStatusArray has no header. Record actual receipt time above
    // and each goal's own goal_info.stamp below; never invent a message stamp.
    record["status_array_has_header"] = false;
    record["goals"] = Json::array();
    for (const auto & item : array.status_list) {
      if (record["goals"].size() >= kMaximumGoals) {++dropped_samples_; break;}
      const auto uuid = uuid_text(item.goal_info.goal_id);
      const auto source = stamp_ns(item.goal_info.stamp);
      record["goals"].push_back({{"uuid", uuid}, {"goal_source_ns", source},
          {"status", item.status}, {"status_name", status_name(item.status)}});
      const auto key = action + "/" + uuid;
      if (goals_.size() >= kMaximumGoals && goals_.count(key) == 0) {
        ++dropped_samples_; continue;
      }
      auto & goal = goals_[key];
      goal.action = action; goal.goal_source_ns = source;
      if (goal.transitions.empty() || item.status != goal.last_status) {
        auto transition = arrival(); transition["status"] = item.status;
        transition["status_name"] = status_name(item.status);
        append(goal.transitions, std::move(transition));
      }
      goal.last_status = item.status;
      if (item.status == 2) {
        goal.executing_observed = true;
        if (selected_uuid_.empty() && action == expected_action_ && first_clock_ > 0 &&
          source >= first_clock_ && source <= now().nanoseconds() + 100000000LL &&
          (explicit_uuid_.empty() || explicit_uuid_ == uuid))
        {
          selected_uuid_ = uuid;
          std::cout << "Selected " << action << " EXECUTING goal UUID " << uuid <<
            " goal_source_ns=" << source << std::endl;
        }
      }
    }
    append(status_arrays_, std::move(record));
  }

  void mission(bool result, const std::string & text)
  {
    auto row = arrival();
    if (text.size() > 8 * 1024 * 1024) {
      row["parse_error"] = "message_exceeds_8MiB_limit";
      ++dropped_samples_;
      append(result ? mission_result_rows_ : mission_status_rows_, std::move(row));
      return;
    }
    try {
      row["message"] = Json::parse(text);
      if (result) {
        const auto & message = row["message"];
        const auto status = message.value("status", "");
        if (mission_terminal_ns_ == 0 &&
          (status == "completed" || status == "failed" || status == "cancelled"))
        {
          mission_terminal_ns_ = now().nanoseconds();
          mission_terminal_status_ = status;
          result_identity_ = message.value("source_identity", "");
        }
      }
    } catch (const Json::exception & error) {
      row["parse_error"] = error.what(); row["raw_text"] = text;
    }
    append(result ? mission_result_rows_ : mission_status_rows_, std::move(row));
  }

  Json graph_qos()
  {
    Json result = Json::object();
    for (const auto & topic : {"/navigate_to_pose/_action/status", "/spin/_action/status", "/odom",
        "/cmd_vel", "/search/mission_status", "/search/mission_result"})
    {
      result[topic] = Json::array();
      for (const auto & endpoint : get_publishers_info_by_topic(topic)) {
        const auto profile = endpoint.qos_profile().get_rmw_qos_profile();
        const auto ns = endpoint.node_namespace();
        const auto name = (ns == "/" ? ns : ns + "/") + endpoint.node_name();
        result[topic].push_back({{"node", name},
            {"type", endpoint.topic_type()}, {"reliability", static_cast<int>(profile.reliability)},
            {"durability", static_cast<int>(profile.durability)}, {"depth", profile.depth},
            {"reliability_name", profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE ?
              "RELIABLE" : "BEST_EFFORT_OR_OTHER"},
            {"durability_name", profile.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE ?
              "VOLATILE" : "TRANSIENT_LOCAL_OR_OTHER"}});
      }
    }
    return result;
  }

  std::string output_, identity_, expected_action_, expected_terminal_, expected_mission_;
  std::string explicit_uuid_, selected_uuid_, mission_terminal_status_, result_identity_;
  double duration_ = 45, zero_duration_ = 3;
  Steady::time_point started_;
  Steady::time_point last_clock_progress_wall_ = Steady::now();
  Steady::time_point last_qos_wall_ = Steady::now();
  int64_t first_clock_ = 0, last_clock_ = 0, mission_terminal_ns_ = 0;
  std::size_t clock_progressions_ = 0, clock_rewinds_ = 0, dropped_samples_ = 0;
  std::map<std::string, std::size_t> status_counts_;
  std::map<std::string, GoalRecord> goals_;
  Json initial_qos_, status_arrays_ = Json::array(), odometry_ = Json::array();
  Json commands_ = Json::array(), mission_status_rows_ = Json::array();
  Json mission_result_rows_ = Json::array(), clocks_ = Json::array();
  Json qos_history_ = Json::array();
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr navigate_, spin_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_status_, mission_result_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  int result = 2;
  try {
    auto collector = std::make_shared<StopActionCollector>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(collector);
    const auto started = Steady::now();
    while (rclcpp::ok() && !interrupted &&
      std::chrono::duration<double>(Steady::now() - started).count() < collector->duration())
    {
      collector->sample_clock();
      executor.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    result = collector->write_result() ? 0 : 1;
    executor.remove_node(collector);
  } catch (const std::exception & error) {
    std::cerr << "Stop/action collector error: " << error.what() << std::endl;
  }
  rclcpp::shutdown();
  return result;
}
