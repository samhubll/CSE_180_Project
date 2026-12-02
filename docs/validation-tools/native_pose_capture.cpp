// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Validation truth recorder only. Never publishes or seeds localization.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <openssl/evp.h>
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
using Json = nlohmann::json;
using Steady = std::chrono::steady_clock;
constexpr char kTopic[] = "/world/warehouse/pose/info";
volatile std::sig_atomic_t interrupted = 0;
void stop_requested(int signal) {interrupted = signal;}
bool identity_valid(const std::string & value)
{
  return value.size() == 64 && std::all_of(value.begin(), value.end(), [](char c) {
      return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');});
}
std::string sha256_file(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> digest(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!file || !digest || EVP_DigestInit_ex(digest.get(), EVP_sha256(), nullptr) != 1) {
    throw std::runtime_error("Cannot initialize SHA256 for " + path);
  }
  std::array<char, 65536> buffer;
  while (file.read(buffer.data(), buffer.size()) || file.gcount()) {
    if (EVP_DigestUpdate(digest.get(), buffer.data(), file.gcount()) != 1) {
      throw std::runtime_error("SHA256 update failed");
    }
  }
  if (!file.eof()) {throw std::runtime_error("Cannot finish SHA256 input");}
  unsigned char bytes[EVP_MAX_MD_SIZE]; unsigned length = 0;
  if (EVP_DigestFinal_ex(digest.get(), bytes, &length) != 1) {throw std::runtime_error("SHA256 final failed");}
  std::ostringstream result;
  for (unsigned i = 0; i < length; ++i) {result << std::hex << std::setw(2) << std::setfill('0') << unsigned(bytes[i]);}
  return result.str();
}
int reserve_file(const std::string & path)
{
  const auto parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) {std::filesystem::create_directories(parent);}
  const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (fd < 0) {throw std::runtime_error("Require NEW exclusively writable output: " + path);}
  return fd;
}
struct NativePose
{
  int64_t source = 0; uint32_t id = 0;
  std::array<double, 3> xyz;
  std::array<double, 4> q;  // xyzw, unchanged
};
std::optional<NativePose> parse_native(const gz::msgs::Pose_V & message)
{
  const gz::msgs::Pose * root = nullptr;
  for (const auto & pose : message.pose()) {
    if (pose.name() != "turtlebot4") {continue;}
    if (root) {throw std::runtime_error("duplicate_exact_root");}
    root = &pose;
  }
  if (!root) {return std::nullopt;}  // Other scene updates are not robot measurements.
  if (!message.has_header() || !message.header().has_stamp()) {throw std::runtime_error("missing_stamp");}
  const auto & stamp = message.header().stamp();
  if (stamp.sec() < 0 || stamp.nsec() < 0 || stamp.nsec() >= 1000000000 ||
    stamp.sec() > (std::numeric_limits<int64_t>::max() - stamp.nsec()) / 1000000000LL)
  {throw std::runtime_error("invalid_integer_stamp");}
  NativePose result; result.source = stamp.sec() * 1000000000LL + stamp.nsec(); result.id = root->id();
  if (result.source <= 0 || result.id == 0 || !root->has_position() || !root->has_orientation()) {
    throw std::runtime_error("zero_stamp_id_or_missing_pose");
  }
  const auto & p = root->position(); const auto & q = root->orientation();
  result.xyz = {p.x(), p.y(), p.z()}; result.q = {q.x(), q.y(), q.z(), q.w()};
  if (!std::all_of(result.xyz.begin(), result.xyz.end(), [](double x) {return std::isfinite(x);}) ||
    !std::all_of(result.q.begin(), result.q.end(), [](double x) {return std::isfinite(x);}))
  {throw std::runtime_error("nonfinite_pose");}
  double norm = 0; for (double x : result.q) {norm += x * x;}
  if (!std::isfinite(norm) || std::abs(norm - 1) > 0.01) {throw std::runtime_error("nonunit_quaternion");}
  return result;
}
struct NativeHistory
{
  std::optional<NativePose> last;
  std::size_t duplicates = 0; int64_t maximum_gap = 0;
  bool accept(const NativePose & pose)
  {
    if (last) {
      if (pose.id != last->id) {throw std::runtime_error("root_id_changed");}
      if (pose.source < last->source) {throw std::runtime_error("native_source_rewind");}
      if (pose.source == last->source) {
        bool same_q = pose.q == last->q, opposite_q = true;
        for (std::size_t i = 0; i < 4; ++i) {opposite_q &= pose.q[i] == -last->q[i];}
        if (pose.xyz != last->xyz || !(same_q || opposite_q)) {throw std::runtime_error("conflicting_duplicate_source");}
        ++duplicates; return false;
      }
      maximum_gap = std::max(maximum_gap, pose.source - last->source);
    }
    last = pose; return true;
  }
};
Json native_row(const NativePose & p, int64_t arrival_clock, double wall)
{
  return {{"header", {{"stamp", {{"sec", p.source / 1000000000LL}, {"nsec", p.source % 1000000000LL}}}}},
    {"pose", Json::array({{{"name", "turtlebot4"}, {"id", p.id},
      {"position", {{"x", p.xyz[0]}, {"y", p.xyz[1]}, {"z", p.xyz[2]}}},
      {"orientation", {{"x", p.q[0]}, {"y", p.q[1]}, {"z", p.q[2]}, {"w", p.q[3]}}}}})},
    {"arrival_clock_ns", arrival_clock}, {"arrival_wall_sec", wall}};
}
bool within_budget(int64_t rows, int64_t bytes, std::size_t next_bytes,
  int64_t maximum_rows, int64_t maximum_bytes)
{
  return rows >= 0 && bytes >= 0 && rows < maximum_rows && bytes <= maximum_bytes &&
         next_bytes <= static_cast<uint64_t>(maximum_bytes - bytes);
}
struct MissionInterval {int64_t start, end; std::string status, mode;};
MissionInterval mission_interval(const Json & j, const std::string & identity, int64_t armed_source)
{
  if (j.at("source_identity").get<std::string>() != identity ||
    !j.at("schema_version").is_number_integer() || j.at("schema_version") != 1 ||
    !j.at("start_sim_ns").is_number_integer() || !j.at("end_sim_ns").is_number_integer())
  {
    throw std::runtime_error("mission_identity_or_schema_mismatch");
  }
  MissionInterval result{j.at("start_sim_ns").get<int64_t>(), j.at("end_sim_ns").get<int64_t>(),
    j.at("status").get<std::string>(), j.at("mode").get<std::string>()};
  if ((result.status != "completed" && result.status != "failed" && result.status != "cancelled") ||
    (result.mode != "full" && result.mode != "smoke") || result.start < armed_source || result.end <= result.start)
  {throw std::runtime_error("invalid_or_stale_mission_interval");}
  return result;
}
rclcpp::NodeOptions observer_options()
{
  rclcpp::NodeOptions options;
  options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)
    .parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  return options;
}
class NativeCapture : public rclcpp::Node
{
public:
  NativeCapture() : Node("validation_native_pose_capture", observer_options()), began_(Steady::now())
  {
    identity_ = declare_parameter<std::string>("source_identity", "");
    output_ = declare_parameter<std::string>("output_path", "");
    metadata_ = declare_parameter<std::string>("metadata_path", output_ + ".meta.json");
    mission_ = declare_parameter<std::string>("mission_result_path", "");
    duration_ = declare_parameter<double>("duration_wall_sec", 21600.0);
    maximum_rows_ = declare_parameter<int64_t>("maximum_samples", 8000000);
    maximum_bytes_ = declare_parameter<int64_t>("maximum_output_bytes", 2147483648LL);
    const bool ack = declare_parameter<bool>("acknowledge_gazebo_validation", false);
    if (!ack || !get_parameter("use_sim_time").as_bool() || !identity_valid(identity_) ||
      !std::isfinite(duration_) || duration_ < 3 || duration_ > 21600 ||
      maximum_rows_ < 2 || maximum_rows_ > 10000000 || maximum_bytes_ < 1024 || maximum_bytes_ > 4294967296LL ||
      output_.empty() || metadata_.empty() || output_ == metadata_ ||
      (!mission_.empty() && (mission_ == output_ || mission_ == metadata_ || mission_ == metadata_ + ".tmp")) ||
      std::filesystem::exists(output_) || std::filesystem::exists(metadata_) ||
      std::filesystem::exists(metadata_ + ".tmp") || (!mission_.empty() && std::filesystem::exists(mission_)))
    {throw std::runtime_error("Require validation ACK, sim time, source CID, NEW paths, bounded duration/budget and absent mission result");}
    binary_sha_ = sha256_file("/proc/self/exe");
    close(reserve_file(metadata_ + ".tmp"));
    stream_ = fdopen(reserve_file(output_), "w");
    if (!stream_) {throw std::runtime_error("Cannot open native JSONL stream");}
  }
  ~NativeCapture() override {if (stream_) {std::fclose(stream_);}}
  double wall() const {return std::chrono::duration<double>(Steady::now() - began_).count();}
  void fail(const std::string & reason)
  {std::lock_guard<std::mutex> lock(mutex_); fault_ = reason; complete_ = false;}
  void start()
  {
    native_ = std::make_unique<gz::transport::Node>();
    auto weak = std::weak_ptr<NativeCapture>(std::static_pointer_cast<NativeCapture>(shared_from_this()));
    if (!native_->Subscribe<gz::msgs::Pose_V>(kTopic, [weak](const gz::msgs::Pose_V & message) {
        if (auto capture = weak.lock()) {capture->record(message);}
      })) {throw std::runtime_error("Native subscription failed");}
  }
  bool tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t clock = now().nanoseconds();
    if (clock < last_clock_) {fault_ = "ros_clock_rewind";}
    if (clock > last_clock_) {++progressions_; clock_progress_wall_ = wall(); if (!first_clock_) {first_clock_ = clock;}}
    last_clock_ = clock;
    if (!ready_ && progressions_ >= 2 && rows_ >= 2 && get_clock()->ros_time_is_active()) {
      ready_ = true; ready_wall_ = wall();
      std::cout << "Capture ready: clock progressing and valid native turtlebot4 received." << std::endl;
    }
    if (ready_ && !mission_.empty() && !terminal_ && std::filesystem::exists(mission_)) {
      try {
        if (std::filesystem::file_size(mission_) > 67108864) {throw std::runtime_error("mission_result_too_large");}
        std::ifstream file(mission_); Json j; file >> j;
        terminal_ = mission_interval(j, identity_, first_source_); terminal_seen_wall_ = wall();
      } catch (const std::exception & error) {fault_ = error.what();}
    }
    if (terminal_ && history_.last && history_.last->source >= terminal_->end && clock >= terminal_->end) {
      reason_ = "matching_mission_terminal_and_native_tail"; complete_ = true; return false;
    }
    if (terminal_ && wall() - terminal_seen_wall_ > 3) {fault_ = "native_tail_missing_after_terminal";}
    if (!fault_.empty()) {reason_ = fault_; return false;}
    if (wall() >= duration_) {complete_ = mission_.empty(); reason_ = complete_ ? "duration_elapsed" : "mission_terminal_deadline"; return false;}
    return true;
  }
  int finish()
  {
    {std::lock_guard<std::mutex> lock(mutex_); active_ = false;}
    if (native_) {native_->Unsubscribe(kTopic); native_.reset();}
    std::lock_guard<std::mutex> lock(mutex_);
    if (stream_) {
      if (std::fflush(stream_) || fsync(fileno(stream_))) {fault_ = "output_flush_failed";}
      std::fclose(stream_); stream_ = nullptr;
    }
    const double collected = wall();
    const bool fresh = ready_ && collected - last_native_wall_ <= 3 && collected - clock_progress_wall_ <= 3;
    const bool interval_covered = terminal_ && first_source_ <= terminal_->start && history_.last && history_.last->source >= terminal_->end;
    const bool completed = complete_ && interrupted == 0 && fault_.empty();
    const bool pass = completed && fresh && rows_ >= 2 && malformed_ == 0 &&
      get_clock()->get_clock_type() == RCL_ROS_TIME && get_clock()->ros_time_is_active() &&
      (mission_.empty() || interval_covered);
    const auto raw_sha = sha256_file(output_);
    Json result = {{"schema_version", 1}, {"collector_protocol_version", 2}, {"tool", "native_pose_capture"},
      {"collector_source_sha256", NATIVE_POSE_CAPTURE_SOURCE_SHA}, {"collector_binary_sha256", binary_sha_},
      {"source_context_identity", identity_}, {"acknowledge_gazebo_validation", true}, {"use_sim_time", true},
      {"native_topic", kTopic}, {"exact_native_model", "turtlebot4"}, {"native_root_id", history_.last ? history_.last->id : 0},
      {"output_path", output_}, {"output_sha256", raw_sha},
      {"output_bytes", std::filesystem::file_size(output_)}, {"complete_row_bytes", bytes_},
      {"planned_collection_wall_sec", duration_}, {"collection_wall_sec", collected},
      {"collection_completed", completed}, {"interrupted", interrupted != 0},
      {"interruption_signal", static_cast<int>(interrupted)}, {"stop_reason", interrupted ? "interrupted" : reason_},
      {"fault", fault_}, {"recording_checks_pass", pass && interrupted == 0}, {"pass", pass && interrupted == 0},
      {"ready", ready_}, {"ready_wall_sec", ready_wall_}, {"clock_progressions", progressions_},
      {"first_clock_ns", first_clock_}, {"last_clock_ns", last_clock_}, {"first_source_ns", first_source_},
      {"last_source_ns", history_.last ? history_.last->source : 0}, {"maximum_source_gap_ns", history_.maximum_gap},
      {"maximum_absolute_native_ros_clock_delta_ns", maximum_clock_skew_},
      {"allowed_absolute_native_ros_clock_delta_ns", 5000000000LL},
      {"received_messages", received_}, {"recorded_samples", rows_}, {"identical_duplicates_ignored", history_.duplicates},
      {"messages_without_exact_root", without_root_}, {"preclock_messages_ignored", preclock_},
      {"malformed_samples", malformed_}, {"rejections", rejections_},
      {"maximum_samples", maximum_rows_}, {"maximum_output_bytes", maximum_bytes_},
      {"mission_result_path", mission_}, {"mission_interval_covered", interval_covered},
      {"mission_status", terminal_ ? terminal_->status : "unobserved"}, {"mission_mode", terminal_ ? terminal_->mode : "unobserved"},
      {"publishes_native_or_ros_data", false}, {"sends_motion_or_truth_seed", false}, {"mission_pass_claimed", false},
      {"interpretation", "Recording integrity only. Native validation truth is never supplied to ROS, localization, goals or detections; no mission or accuracy PASS is inferred."}};
    if (interrupted) {result["collection_completed"] = false;}
    std::ofstream file(metadata_ + ".tmp"); file << result.dump(2) << '\n'; file.close();
    if (!file) {throw std::runtime_error("Cannot write native metadata");}
    if (interrupted) {
      result["interrupted"] = true; result["interruption_signal"] = static_cast<int>(interrupted);
      result["collection_completed"] = result["recording_checks_pass"] = result["pass"] = false;
      result["stop_reason"] = "interrupted";
      std::ofstream rewrite(metadata_ + ".tmp"); rewrite << result.dump(2) << '\n'; rewrite.close();
      if (!rewrite) {throw std::runtime_error("Cannot preserve interrupted metadata");}
    }
    std::filesystem::rename(metadata_ + ".tmp", metadata_);
    std::cout << "Recorded " << rows_ << " native poses, " << bytes_ << " bytes; recording pass=" << result["pass"] << std::endl;
    return result["pass"].get<bool>() ? 0 : 1;
  }
private:
  void record(const gz::msgs::Pose_V & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || !fault_.empty()) {return;}
    ++received_;
    const auto clock = now().nanoseconds();
    if (clock <= 0 || !get_clock()->ros_time_is_active()) {++preclock_; return;}
    try {
      auto pose = parse_native(message); if (!pose) {++without_root_; return;}
      const auto skew = pose->source > clock ? pose->source - clock : clock - pose->source;
      maximum_clock_skew_ = std::max(maximum_clock_skew_, skew);
      if (skew > 5000000000LL) {throw std::runtime_error("native_ros_clock_epoch_mismatch");}
      auto next_history = history_;
      if (!next_history.accept(*pose)) {history_ = next_history; return;}
      const auto line = native_row(*pose, clock, wall()).dump() + '\n';
      if (!within_budget(rows_, bytes_, line.size(), maximum_rows_, maximum_bytes_)) {throw std::runtime_error("output_budget_overflow");}
      if (std::fwrite(line.data(), 1, line.size(), stream_) != line.size()) {throw std::runtime_error("output_write_failed");}
      history_ = next_history;
      ++rows_; bytes_ += line.size(); if (!first_source_) {first_source_ = pose->source;}
      last_native_wall_ = wall();
    } catch (const std::exception & error) {
      ++malformed_; fault_ = error.what(); rejections_[fault_] = rejections_.value(fault_, 0) + 1;
    }
  }
  Steady::time_point began_; std::mutex mutex_;
  std::unique_ptr<gz::transport::Node> native_; FILE * stream_ = nullptr;
  NativeHistory history_; std::optional<MissionInterval> terminal_;
  Json rejections_ = Json::object();
  std::string identity_, output_, metadata_, mission_, binary_sha_, reason_ = "not_completed", fault_;
  double duration_ = 21600, ready_wall_ = -1, clock_progress_wall_ = 0, last_native_wall_ = 0, terminal_seen_wall_ = 0;
  int64_t maximum_rows_ = 0, maximum_bytes_ = 0, rows_ = 0, bytes_ = 0;
  int64_t first_source_ = 0, first_clock_ = 0, last_clock_ = 0;
  int64_t maximum_clock_skew_ = 0;
  std::size_t received_ = 0, without_root_ = 0, preclock_ = 0, malformed_ = 0, progressions_ = 0;
  bool active_ = true, ready_ = false, complete_ = false;
};

int self_test()
{
  std::size_t checks = 0;
  auto check = [&](bool ok, const std::string & name) {++checks; if (!ok) {throw std::runtime_error("Self-test: " + name);}};
  auto bad = [&](auto operation, const std::string & name) {bool rejected = false; try {operation();} catch (const std::exception &) {rejected = true;} check(rejected, name);};
  gz::msgs::Pose_V message; message.mutable_header()->mutable_stamp()->set_sec(1);
  message.mutable_header()->mutable_stamp()->set_nsec(2);
  auto * decoy = message.add_pose(); decoy->set_name("turtlebot4::base_link");
  auto * root = message.add_pose(); root->set_name("turtlebot4"); root->set_id(37);
  root->mutable_position()->set_z(-0.004); root->mutable_orientation()->set_w(1);
  auto pose = *parse_native(message);
  check(pose.source == 1000000002LL && pose.id == 37 && pose.xyz[2] == -0.004, "exact model and integer stamp");
  check(native_row(pose, 17, 0.5)["pose"].size() == 1, "only root serialized");
  auto wrong = message; wrong.mutable_pose(1)->set_name("turtlebot4_visual"); check(!parse_native(wrong), "decoys ignored");
  auto duplicate = message; *duplicate.add_pose() = *root; bad([&]() {parse_native(duplicate);}, "duplicate exact root");
  auto broken = message; broken.clear_header(); bad([&]() {parse_native(broken);}, "missing header");
  broken = message; broken.mutable_header()->clear_stamp(); bad([&]() {parse_native(broken);}, "missing stamp");
  for (auto sec : {int64_t(-1), std::numeric_limits<int64_t>::max()}) {
    broken = message; broken.mutable_header()->mutable_stamp()->set_sec(sec); bad([&]() {parse_native(broken);}, "bad seconds");
  }
  broken = message; broken.mutable_header()->mutable_stamp()->set_nsec(1000000000); bad([&]() {parse_native(broken);}, "bad nanoseconds");
  broken = message; broken.mutable_header()->mutable_stamp()->set_sec(0); broken.mutable_header()->mutable_stamp()->set_nsec(0); bad([&]() {parse_native(broken);}, "zero source");
  broken = message; broken.mutable_pose(1)->set_id(0); bad([&]() {parse_native(broken);}, "zero ID");
  broken = message; broken.mutable_pose(1)->mutable_position()->set_x(std::numeric_limits<double>::quiet_NaN()); bad([&]() {parse_native(broken);}, "nonfinite position");
  broken = message; broken.mutable_pose(1)->mutable_orientation()->set_w(std::numeric_limits<double>::infinity()); bad([&]() {parse_native(broken);}, "nonfinite quaternion");
  broken = message; broken.mutable_pose(1)->mutable_orientation()->set_w(0); bad([&]() {parse_native(broken);}, "zero quaternion");
  broken = message; broken.mutable_pose(1)->mutable_orientation()->set_w(2); bad([&]() {parse_native(broken);}, "nonunit quaternion");
  NativeHistory history; check(history.accept(pose), "first source"); check(!history.accept(pose), "identical duplicate ignored");
  auto changed = pose; changed.q[3] = -1; check(!history.accept(changed), "opposite quaternion same rotation");
  changed = pose; changed.xyz[0] = 0.6; bad([&]() {history.accept(changed);}, "conflicting duplicate");
  changed = pose; --changed.source; bad([&]() {history.accept(changed);}, "native rewind");
  changed = pose; ++changed.source; ++changed.id; bad([&]() {history.accept(changed);}, "ID change");
  changed = pose; changed.source += 36000000; check(history.accept(changed) && history.maximum_gap == 36000000, "forward source gap");
  const std::string cid(64, 'a'); Json terminal = {{"schema_version", 1}, {"source_identity", cid}, {"start_sim_ns", 20}, {"end_sim_ns", 40}, {"status", "failed"}, {"mode", "smoke"}};
  check(mission_interval(terminal, cid, 10).status == "failed", "failed mission still recordable");
  auto cancellation = terminal; cancellation["status"] = "cancelled";
  check(mission_interval(cancellation, cid, 10).status == "cancelled", "cancelled smoke recording interval");
  cancellation["mode"] = "full";
  check(mission_interval(cancellation, cid, 10).mode == "full", "cancelled full recording interval");
  check(mission_interval(cancellation, cid, 20).start == 20, "cancelled start exactly at armed boundary");
  bad([&]() {mission_interval(cancellation, std::string(64, 'b'), 10);}, "cancelled wrong source rejected");
  bad([&]() {mission_interval(cancellation, cid, 30);}, "cancelled stale interval rejected");
  auto invalid_cancel = cancellation; invalid_cancel["end_sim_ns"] = 20;
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled zero duration rejected");
  invalid_cancel = cancellation; invalid_cancel["end_sim_ns"] = 19;
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled backward interval rejected");
  invalid_cancel = cancellation; invalid_cancel["mode"] = "unsupported";
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled bad mode rejected");
  invalid_cancel = cancellation; invalid_cancel["start_sim_ns"] = 20.5;
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled fractional start rejected");
  invalid_cancel = cancellation; invalid_cancel["end_sim_ns"] = 40.5;
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled fractional end rejected");
  invalid_cancel = cancellation; invalid_cancel["schema_version"] = 2;
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "cancelled unknown schema rejected");
  invalid_cancel = cancellation; invalid_cancel["status"] = "running";
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "nonterminal running status rejected");
  invalid_cancel = cancellation; invalid_cancel["status"] = "canceled";
  bad([&]() {mission_interval(invalid_cancel, cid, 10);}, "unrecognized spelling rejected");
  bad([&]() {mission_interval(terminal, std::string(64, 'b'), 10);}, "wrong mission source");
  bad([&]() {mission_interval(terminal, cid, 30);}, "stale mission interval");
  terminal["end_sim_ns"] = 19; bad([&]() {mission_interval(terminal, cid, 10);}, "backward mission interval");
  terminal["end_sim_ns"] = 40.5; bad([&]() {mission_interval(terminal, cid, 10);}, "noninteger mission stamp");
  check(identity_valid(cid) && !identity_valid("bad") && !identity_valid(std::string(64, 'g')), "CID format");
  check(within_budget(1, 500, 524, 2, 1024), "exact byte boundary");
  check(!within_budget(1, 500, 525, 2, 1024) && !within_budget(2, 0, 1, 2, 1024), "row and byte overflow");
  check(!within_budget(0, 1025, 1, 2, 1024), "invalid existing byte count");
  char temporary[] = "/tmp/cse180-native-selftest-XXXXXX";
  const auto directory = mkdtemp(temporary);
  if (!directory) {throw std::runtime_error("Cannot create isolated self-test directory");}
  const std::string file = std::string(directory) + "/new-evidence";
  const int reserved = reserve_file(file);
  check(write(reserved, "abc", 3) == 3, "write isolated evidence"); close(reserved);
  bad([&]() {close(reserve_file(file));}, "existing evidence not overwritten");
  check(sha256_file(file) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
    "actual output SHA256");
  std::filesystem::remove_all(directory);
  std::cout << Json({{"collector_protocol_version", 2}, {"self_test_checks", checks}, {"all_checks_pass", true}, {"no_ros_or_native_transport_initialized", true}, {"not_simulator_acceptance", true}}).dump(2) << std::endl;
  return 0;
}
}  // namespace
int main(int argc, char ** argv)
{
  try {if (argc == 2 && std::string(argv[1]) == "--self-test") {return self_test();}}
  catch (const std::exception & e) {std::cerr << e.what() << std::endl; return 1;}
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_requested); std::signal(SIGTERM, stop_requested);
  int result = 2;
  std::shared_ptr<NativeCapture> capture;
  try {
    capture = std::make_shared<NativeCapture>(); capture->start();
    rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(capture);
    while (rclcpp::ok() && !interrupted && capture->tick()) {executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    result = capture->finish(); executor.remove_node(capture);
  } catch (const std::exception & e) {
    std::cerr << "native_pose_capture: " << e.what() << std::endl;
    if (capture) {
      try {capture->fail(e.what()); result = capture->finish();}
      catch (const std::exception & final_error) {std::cerr << "Native metadata failure: " << final_error.what() << std::endl;}
    }
  }
  rclcpp::shutdown(); return result;
}
