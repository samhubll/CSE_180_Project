// Validation only: parent ROS subscriptions and fork/exec of a clock-only child.
// No velocity/pose publishers, motion goals, map queries or truth access.
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void stop_requested(int signal) {interrupted = signal;}
double elapsed(Steady::time_point began)
{
  return std::chrono::duration<double>(Steady::now() - began).count();
}
Json descriptor_snapshot()
{
  Json result = Json::array();
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/fd")) {
    const auto name = entry.path().filename().string();
    int fd = -1;
    try {fd = std::stoi(name);} catch (const std::exception &) {continue;}
    std::error_code error;
    const auto target = std::filesystem::read_symlink(entry.path(), error);
    const int flags = fcntl(fd, F_GETFD);
    result.push_back({{"fd", fd}, {"target", error ? "unavailable" : target.string()},
      {"getfd_flags", flags}, {"cloexec", flags >= 0 && (flags & FD_CLOEXEC) != 0}});
  }
  return result;
}
void write_result(const std::string & path, const Json & result)
{
  std::ofstream output(path + ".tmp"); output << result.dump(2) << '\n'; output.close();
  if (!output) {throw std::runtime_error("Cannot write launcher evidence");}
  std::filesystem::rename(path + ".tmp", path);
}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_requested); std::signal(SIGTERM, stop_requested);
  const auto began = Steady::now();
  std::string output;
  pid_t child = -1;
  Json result = {{"schema_version", 1}, {"tool", "ros_parent_fork_clock_launcher"},
    {"source_sha256", FORK_LAUNCHER_SOURCE_SHA}, {"motion_or_pose_publish_calls", 0},
    {"action_or_service_requests", 0}, {"truth_access", false}};
  int exit_code = 2;
  try {
    auto parent = std::make_shared<rclcpp::Node>("validation_fork_clock_parent");
    const bool acknowledged = parent->declare_parameter<bool>("acknowledge_validation", false);
    const bool close_fds = parent->declare_parameter<bool>("close_child_fds", false);
    const auto executable = parent->declare_parameter<std::string>("child_executable", "");
    const auto child_output = parent->declare_parameter<std::string>("child_output_path", "");
    output = parent->declare_parameter<std::string>("output_path", "");
    if (!parent->get_parameter("use_sim_time").as_bool() || !acknowledged || output.empty() ||
      child_output.empty() || executable.empty() || access(executable.c_str(), X_OK) != 0 ||
      std::filesystem::exists(output) || std::filesystem::exists(output + ".tmp") ||
      std::filesystem::exists(child_output) || std::filesystem::exists(child_output + ".tmp")) {
      throw std::runtime_error("Require sim time, acknowledgement, executable and NEW output/child_output paths");
    }
    for (const auto & path : {output, child_output}) {
      const auto dir = std::filesystem::path(path).parent_path();
      if (!dir.empty()) {std::filesystem::create_directories(dir);}
    }
    size_t receipts = 0;
    int64_t last_source = 0;
    double last_receipt_wall = -1;
    Json clocks = Json::array();
    auto subscription = parent->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [&](rosgraph_msgs::msg::Clock::ConstSharedPtr message) {
        ++receipts;
        last_source = int64_t(message->clock.sec) * 1000000000LL + message->clock.nanosec;
        last_receipt_wall = elapsed(began);
        if (clocks.size() < 10000) {
          clocks.push_back({{"source_ns", last_source}, {"receipt_wall_sec", last_receipt_wall}});
        }
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(parent);
    while (rclcpp::ok() && interrupted == 0 && elapsed(began) < 10 &&
      (receipts < 3 || parent->now().nanoseconds() <= 0)) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!rclcpp::ok() || interrupted != 0 || receipts < 3 || last_source <= 0 ||
      elapsed(began) - last_receipt_wall > 0.5 || !parent->get_clock()->ros_time_is_active()) {
      throw std::runtime_error("Parent never obtained fresh actual clock before fork");
    }
    // Prepare all heap-owned arguments BEFORE fork. The child uses syscalls
    // only until exec, matching production's multithreaded ROS-parent boundary.
    std::vector<std::string> storage = {executable, "--ros-args", "-p", "use_sim_time:=true",
      "-p", "mode:=clock_probe", "-p", "acknowledge_validation:=true", "-p",
      "output_path:=" + child_output};
    std::vector<char *> arguments;
    for (auto & arg : storage) {arguments.push_back(arg.data());}
    arguments.push_back(nullptr);
    result["configuration"] = {{"use_sim_time", true}, {"close_child_fds", close_fds},
      {"child_executable", executable}, {"child_output_path", child_output},
      {"parent_startup_wall_limit_sec", 10}, {"child_wall_limit_sec", 16}};
    result["parent_pid"] = getpid();
    result["parent_descriptors_before_fork"] = descriptor_snapshot();
    result["parent_source_before_fork_ns"] = last_source;
    result["parent_receipts_before_fork"] = receipts;
    result["status"] = "parent_ready_before_fork";
    write_result(output, result);
    const auto child_began = Steady::now();
    child = fork();
    if (child == 0) {
      setpgid(0, 0);
      prctl(PR_SET_PDEATHSIG, SIGKILL);
      if (getppid() == 1) {_exit(125);}
      if (close_fds && syscall(SYS_close_range, 3U, ~0U, 0U) != 0) {_exit(126);}
      execv(executable.c_str(), arguments.data());
      _exit(127);
    }
    if (child < 0) {throw std::runtime_error("fork failed");}
    setpgid(child, child);
    result["child_pid"] = child;
    int status = 0;
    bool finished = false;
    while (rclcpp::ok() && interrupted == 0 && elapsed(child_began) < 16) {
      executor.spin_some();
      const auto reaped = waitpid(child, &status, WNOHANG);
      if (reaped == child) {finished = true; break;}
      if (reaped < 0) {throw std::runtime_error("waitpid failed");}
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!finished) {kill(-child, SIGKILL); (void)waitpid(child, &status, 0);}
    const auto child_pid = child; child = -1;
    executor.spin_some();
    result["child_pid"] = child_pid;
    result["child_completed_within_wall_limit"] = finished;
    result["child_wall_sec"] = elapsed(child_began);
    result["child_wait_status"] = status;
    result["child_exit_code"] = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    result["parent_source_after_child_ns"] = last_source;
    result["parent_receipts_after_child"] = receipts;
    result["parent_last_clock_receipt_wall_age_sec"] = elapsed(began) - last_receipt_wall;
    result["parent_clock_advanced_while_child_ran"] =
      last_source > result["parent_source_before_fork_ns"].get<int64_t>();
    result["parent_clock_receipts"] = clocks;
    if (std::filesystem::exists(child_output)) {
      std::ifstream file(child_output); Json child_result; file >> child_result;
      result["child_result"] = child_result;
    }
    result["interrupted_signal"] = static_cast<int>(interrupted);
    result["wall_duration_sec"] = elapsed(began);
    result["status"] = "diagnostic_complete";
    write_result(output, result);
    exit_code = finished && WIFEXITED(status) && WEXITSTATUS(status) == 0 &&
      result["parent_clock_advanced_while_child_ran"].get<bool>() ? 0 : 1;
    executor.remove_node(parent);
  } catch (const std::exception & error) {
    if (child > 0) {kill(-child, SIGKILL); (void)waitpid(child, nullptr, 0); child = -1;}
    result["status"] = "launcher_error"; result["reason"] = error.what();
    std::cerr << error.what() << std::endl;
    if (!output.empty() && !std::filesystem::exists(output)) {
      try {write_result(output, result);} catch (const std::exception &) {}
    }
  }
  rclcpp::shutdown();
  return exit_code;
}
