// Independent diagnostic only. No Navigator motion, pose, map, or service method calls.
// MRTP Navigator's constructor advertises its normal publishers/action clients;
// this probe never publishes a message or submits an action/service request.
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include "navigation/navigation.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
double elapsed(Steady::time_point from)
{
  return std::chrono::duration<double>(Steady::now() - from).count();
}
int64_t source_ns(const rosgraph_msgs::msg::Clock & msg)
{
  return int64_t(msg.clock.sec) * 1000000000LL + msg.clock.nanosec;
}
Json qos_json(const rclcpp::QoS & qos)
{
  const auto & q = qos.get_rmw_qos_profile();
  return {{"history", int(q.history)}, {"depth", q.depth},
    {"reliability", int(q.reliability)}, {"durability", int(q.durability)}};
}
Json endpoints(rclcpp::Node & node, bool publishers)
{
  Json rows = Json::array();
  const auto info = publishers ? node.get_publishers_info_by_topic("/clock") :
    node.get_subscriptions_info_by_topic("/clock");
  for (const auto & endpoint : info) {
    std::ostringstream gid;
    for (auto b : endpoint.endpoint_gid()) {
      gid << std::hex << std::setfill('0') << std::setw(2) << unsigned(b);
    }
    rows.push_back({{"node", endpoint.node_name()}, {"namespace", endpoint.node_namespace()},
      {"type", endpoint.topic_type()}, {"gid", gid.str()},
      {"qos", qos_json(endpoint.qos_profile())}});
  }
  return rows;
}
struct ClockReceipt
{
  size_t count = 0;
  size_t progressions = 0;
  int64_t first = 0;
  int64_t last = 0;
  double first_wall = -1;
  double last_wall = -1;
  Json receipts = Json::array();
  void receive(const rosgraph_msgs::msg::Clock & msg, double wall)
  {
    const auto source = source_ns(msg);
    if (count == 0) {first = source; first_wall = wall;}
    if (source > last && last > 0) {++progressions;}
    ++count; last = source; last_wall = wall;
    if (receipts.size() < 10000) {receipts.push_back({{"source_ns", source}, {"wall_sec", wall}});}
  }
  Json json() const
  {
    return {{"count", count}, {"progressions", progressions}, {"first_source_ns", first},
      {"last_source_ns", last}, {"first_receipt_wall_sec", first_wall},
      {"last_receipt_wall_sec", last_wall}, {"receipts", receipts}};
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto begun = Steady::now();
  std::string output;
  Json result = {{"schema_version", 1}, {"tool", "clock_startup_probe"},
    {"probe_source_sha256", PROBE_SOURCE_SHA}, {"motion_or_pose_publish_calls", 0},
    {"action_or_service_requests", 0}, {"truth_access", false},
    {"scope", "Actual MRTP Navigator constructor creates its ordinary resources; no publish/goal/service methods are called."},
    {"repeats", Json::array()}};
  int rc = 2;
  try {
    rclcpp::NodeOptions configuration_options;
    configuration_options.start_parameter_services(false).start_parameter_event_publisher(false)
      .enable_rosout(false).use_clock_thread(false);
    auto configuration = std::make_shared<rclcpp::Node>("clock_probe_configuration", configuration_options);
    if (!configuration->get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Require use_sim_time:=true");
    }
    const auto repeats = configuration->declare_parameter<int>("repeats", 10);
    const double duration = configuration->declare_parameter<double>("duration_per_repeat_wall_sec", 10.0);
    const double gap = configuration->declare_parameter<double>("gap_between_repeats_wall_sec", 0.2);
    const bool persistent = configuration->declare_parameter<bool>("persistent_navigator_executor", false);
    output = configuration->declare_parameter<std::string>("output_path", "");
    result["production_source_identity"] = configuration->declare_parameter<std::string>("source_identity", "unrecorded");
    if (repeats < 1 || repeats > 30 || !std::isfinite(duration) || duration < 0.5 || duration > 15 ||
      !std::isfinite(gap) || gap < 0 || gap > 2 || output.empty()) {
      throw std::runtime_error("Require repeats1..30, duration0.5..15, gap0..2 and NEW output_path");
    }
    const auto parent = std::filesystem::path(output).parent_path();
    if (!parent.empty()) {std::filesystem::create_directories(parent);}
    if (std::filesystem::exists(output)) {throw std::runtime_error("Output already exists");}
    const int reserve = open((output + ".tmp").c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
    if (reserve < 0) {throw std::runtime_error("Cannot exclusively reserve output_path.tmp");}
    close(reserve);
    result["configuration"] = {{"use_sim_time", true}, {"repeats", repeats},
      {"duration_per_repeat_wall_sec", duration}, {"gap_between_repeats_wall_sec", gap},
      {"persistent_navigator_executor", persistent}, {"sampling_wall_sec", 0.1}};
    // A persistent control uses no dedicated clock thread. Its explicit /clock
    // callback and its ROS clock both run on the main executor below.
    rclcpp::NodeOptions control_options;
    control_options.use_global_arguments(false).use_clock_thread(false)
      .start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false)
      .parameter_overrides({rclcpp::Parameter("use_sim_time", true),
        rclcpp::Parameter("start_type_description_service", false)});
    auto control = std::make_shared<rclcpp::Node>("clock_probe_control", control_options);
    ClockReceipt control_receipts;
    auto control_subscription = control->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [&](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
        control_receipts.receive(*msg, elapsed(begun));
      });
    rclcpp::executors::SingleThreadedExecutor control_executor;
    control_executor.add_node(control);
    size_t failed_ros_clock = 0;
    for (int repeat = 1; repeat <= repeats && rclcpp::ok(); ++repeat) {
      const auto constructor_started = Steady::now();
      auto navigator = std::make_shared<Navigator>(false, false);
      const double constructor_wall = elapsed(constructor_started);
      if (!navigator->get_parameter("use_sim_time").as_bool()) {
        throw std::runtime_error("Actual Navigator did not receive use_sim_time:=true");
      }
      const auto start = Steady::now();
      ClockReceipt best_effort, reliable;
      auto best_subscription = navigator->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::QoS(100).best_effort().durability_volatile(),
        [&](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
          best_effort.receive(*msg, elapsed(start));
        });
      auto reliable_subscription = navigator->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::QoS(100).reliable().durability_volatile(),
        [&](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
          reliable.receive(*msg, elapsed(start));
        });
      rclcpp::executors::SingleThreadedExecutor navigator_executor;
      if (persistent) {navigator_executor.add_node(navigator);}
      const auto control_start_count = control_receipts.count;
      Json timeline = Json::array(), graph = Json::array();
      double next_sample = 0, next_graph = 0, first_positive = -1;
      while (rclcpp::ok() && elapsed(start) < duration) {
        control_executor.spin_some();
        if (persistent) {navigator_executor.spin_some();} else {
          // This deliberately matches the production worker's repeated helper.
          rclcpp::spin_some(navigator->get_node_base_interface());
        }
        const double wall = elapsed(start);
        const auto now = navigator->now().nanoseconds();
        if (now > 0 && first_positive < 0) {first_positive = wall;}
        if (wall >= next_sample) {
          timeline.push_back({{"wall_sec", wall}, {"navigator_now_ns", now},
            {"navigator_ros_time_active", navigator->get_clock()->ros_time_is_active()},
            {"best_effort_count", best_effort.count}, {"reliable_count", reliable.count},
            {"control_count", control_receipts.count}, {"control_now_ns", control->now().nanoseconds()}});
          next_sample = wall + 0.1;
        }
        if (wall >= next_graph) {
          graph.push_back({{"wall_sec", wall}, {"publishers", endpoints(*navigator, true)},
            {"subscriptions", endpoints(*navigator, false)}});
          next_graph = wall + 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (persistent) {navigator_executor.remove_node(navigator);}
      const bool ready = navigator->now().nanoseconds() > 0;
      if (!ready) {++failed_ros_clock;}
      Json row = {{"repeat", repeat}, {"constructor_wall_sec", constructor_wall},
        {"duration_wall_sec", elapsed(start)}, {"navigator_name", navigator->get_fully_qualified_name()},
        {"navigator_use_sim_time", navigator->get_parameter("use_sim_time").as_bool()},
        {"navigator_node_options_use_clock_thread", navigator->get_node_options().use_clock_thread()},
        {"navigator_node_options_clock_qos", qos_json(navigator->get_node_options().clock_qos())},
        {"navigator_clock_type", int(navigator->get_clock()->get_clock_type())},
        {"navigator_ros_time_active", navigator->get_clock()->ros_time_is_active()},
        {"first_positive_navigator_now_wall_sec", first_positive}, {"navigator_now_positive", ready},
        {"control_explicit_receipts_during_repeat", control_receipts.count - control_start_count},
        {"best_effort_explicit_clock", best_effort.json()}, {"reliable_explicit_clock", reliable.json()},
        {"timeline", timeline}, {"clock_endpoint_history", graph}};
      result["repeats"].push_back(row);
      std::cout << "repeat=" << repeat << " nav_now=" << navigator->now().nanoseconds()
                << " explicit_best=" << best_effort.count << " explicit_reliable=" << reliable.count
                << " control=" << control_receipts.count - control_start_count
                << " first_positive_wall=" << first_positive << std::endl;
      best_subscription.reset(); reliable_subscription.reset();
      // MRTP CancelTask returns immediately because no action was ever started.
      navigator.reset();
      const auto gap_began = Steady::now();
      while (rclcpp::ok() && elapsed(gap_began) < gap) {
        control_executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
    result["failed_navigator_ros_clock_repeats"] = failed_ros_clock;
    result["control_explicit_clock"] = control_receipts.json();
    result["control_node_options_use_clock_thread"] = control->get_node_options().use_clock_thread();
    result["wall_duration_sec"] = elapsed(begun);
    result["status"] = "diagnostic_complete";
    result["interpretation"] = "Positive explicit callbacks with zero Navigator.now isolate the failure to the TimeSource clock subscription/path, not all delivery to this node. Endpoint discovery alone does not prove sample delivery. No failed startup is repaired or treated as ready.";
    std::ofstream stream(output + ".tmp"); stream << result.dump(2) << '\n'; stream.close();
    if (!stream) {throw std::runtime_error("Cannot write diagnostic output");}
    std::filesystem::rename(output + ".tmp", output);
    rc = 0;
  } catch (const std::exception & error) {
    std::cerr << "clock_startup_probe: " << error.what() << std::endl;
    // A .tmp reservation survives an interrupted diagnostic; never claim PASS.
  }
  rclcpp::shutdown();
  return rc;
}
