// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent search-only TF fault fixture. No goals, poses, people or truth.
#include <algorithm>
#include <array>
#include <regex>
#include <set>
#include "visualization_msgs/msg/marker_array.hpp"
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <limits>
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

// Pure guard policy: shared by runtime and pre-ROS synthetic adversarial checks.
// Local log files are trusted only within the sole-owned mission/PID protocol;
// their text is not a cryptographic signature or independent positive-image proof.
bool unused_guard_path(const std::string & value)
{
  if (value.empty() || !std::filesystem::path(value).is_absolute() || value.back() == '/') {return false;}
  std::error_code error;
  const auto status = std::filesystem::symlink_status(value, error);
  return status.type() == std::filesystem::file_type::not_found;
}
bool new_guard_paths(const std::string & events, const std::string & log)
{return events != log && unused_guard_path(events) && unused_guard_path(log);}

Json marker_witness(const visualization_msgs::msg::MarkerArray & message,
  bool publisher_verified, int64_t current)
{
  if (!publisher_verified || current <= 0 || message.markers.empty() ||
    message.markers.size() > 257) {return nullptr;}
  std::set<int> ids; bool deleteall = false;
  int64_t oldest = std::numeric_limits<int64_t>::max();
  for (const auto & marker : message.markers) {
    const auto source = stamp_ns(marker.header.stamp);
    if (marker.header.frame_id != "map" || source <= 0 || source > current ||
      current - source > 5000000000LL) {return nullptr;}
    oldest = std::min(oldest, source);
    if (marker.action == visualization_msgs::msg::Marker::DELETEALL) {deleteall = true;}
    if (marker.action != visualization_msgs::msg::Marker::ADD) {continue;}
    const auto & p = marker.pose.position; const auto & q = marker.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (marker.ns != "confirmed_people" || marker.id < 0 || !ids.insert(marker.id).second ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(norm) || std::abs(norm - 1) > 0.01) {return nullptr;}
  }
  return {{"source_ns", oldest}, {"deleteall", deleteall}, {"add_ids", ids}};
}

double finite_number_token(const std::string & token)
{
  size_t used=0;const double value=std::stod(token,&used);
  if(used!=token.size() || !std::isfinite(value)){throw std::runtime_error("Invalid finite numeric token");}
  return value;
}

Json evaluate_positive_guard(const std::string & event_text, const std::string & log_text,
  const std::string & identity, int64_t current, int64_t marker_source,
  int64_t marker_receipt, const std::set<int> & marker_ids, bool marker_verified)
{
  try {
    if (!marker_verified || event_text.size() > 8388608 || log_text.size() > 8388608 ||
      current <= 0 || event_text.empty() || log_text.empty()) {return nullptr;}
    Json configuration, home;
    std::istringstream events(event_text); std::string line;
    while (std::getline(events, line)) {
      Json row;
      try {row = Json::parse(line);}
      catch (const Json::exception &) {if (events.eof()) {break;} return nullptr;}
      if (row.value("event", "") == "configuration") {configuration = row;}
      if (row.value("event", "") == "home_recorded") {home = row;}
      if (row.value("event", "") == "epoch_invalidated" ||
        row.value("event", "") == "localization_discontinuity") {return nullptr;}
    }
    if (!configuration.is_object() || configuration.value("source_identity", "") != identity ||
      configuration.value("mode", "") != "smoke" || !home.is_object() ||
      !home.contains("home") || !home.contains("pose_source_ns") ||
      !home["pose_source_ns"].is_number_integer()) {return nullptr;}
    for (const auto * key : {"x", "y", "yaw"}) {
      if (!home["home"].contains(key) || !home["home"][key].is_number() ||
        !std::isfinite(home["home"][key].get<double>())) {return nullptr;}
    }
    const auto home_source = home["pose_source_ns"].get<int64_t>();
    if (home_source <= 0 || current < home_source || marker_source < home_source ||
      marker_receipt < home_source || marker_source > current || marker_receipt > current ||
      current-marker_source > 5000000000LL || current-marker_receipt > 5000000000LL) {return nullptr;}
    // Exact field order/names from search/src/search.cpp RCLCPP_INFO. This does
    // not infer a frame header: production validates it before this log point.
    const std::regex observation(
      R"(Observation source=(\d+)\.(\d{9}) depth_dt_ms=([^ ]+) age=([^ ]+)s support=(\d+)/(\d+) map=\(([^,]+),([^,]+),([^\)]+)\) id=(\d+) images=(\d+) confirmed=(yes|no)(?:\s|$))");
    std::map<int, std::map<int64_t, Json>> by_id;
    std::istringstream log(log_text);
    while (std::getline(log, line)) {
      if (line.find("Observation source=") == std::string::npos) {continue;}
      std::smatch match;
      if (!std::regex_search(line, match, observation)) {return nullptr;}
      const auto seconds = std::stoll(match[1]);
      if (seconds < 0 || seconds > std::numeric_limits<int32_t>::max()) {return nullptr;}
      const int64_t source = seconds*1000000000LL + std::stoll(match[2]);
      const double depth_ms = finite_number_token(match[3]), age = finite_number_token(match[4]);
      const auto valid_pixels = std::stoull(match[5]), total_pixels = std::stoull(match[6]);
      const std::array<double,3> xyz = {finite_number_token(match[7]), finite_number_token(match[8]), finite_number_token(match[9])};
      const int id = std::stoi(match[10]), count = std::stoi(match[11]);
      const bool confirmed = match[12] == "yes";
      if (!std::isfinite(depth_ms) || std::abs(depth_ms) > 20 || !std::isfinite(age) ||
        age < 0 || age > 5 || valid_pixels < 25 || total_pixels == 0 ||
        valid_pixels > total_pixels || double(valid_pixels)/double(total_pixels) < 0.25 ||
        !std::all_of(xyz.begin(), xyz.end(), [](double v) {return std::isfinite(v);}) ||
        id < 0 || count < 1 || (confirmed && count < 2)) {return nullptr;}
      if (source <= home_source || source > current) {continue;}
      const Json row = {{"source_ns",source},{"xyz",xyz},{"id",id},{"observations",count},
        {"confirmed",confirmed},{"depth_dt_ms",depth_ms},{"arrival_age_sim_sec",age},
        {"valid_pixels",valid_pixels},{"total_pixels",total_pixels}};
      const auto existing = by_id[id].find(source);
      if (existing != by_id[id].end() && existing->second != row) {return nullptr;}
      by_id[id][source] = row;
    }
    for (const auto & entry : by_id) {
      int expected_count = 0; bool coherent_counts = true;
      for (const auto & pair : entry.second) {
        ++expected_count;
        if (pair.second["observations"].get<int>() != expected_count ||
          pair.second["confirmed"].get<bool>() != (expected_count >= 2)) {coherent_counts=false;}
      }
      if (!coherent_counts) {continue;}
      if (entry.second.size() < 2 || !marker_ids.count(entry.first)) {continue;}
      const auto & latest = entry.second.rbegin()->second;
      if (!latest["confirmed"].get<bool>() || latest["observations"].get<int>() < 2 ||
        current-latest["source_ns"].get<int64_t>() > 5000000000LL) {continue;}
      Json observations = Json::array();
      for (const auto & pair : entry.second) {observations.push_back(pair.second);}
      return {{"guard","confirmed_prerequisite_guard_v1"},{"configuration",configuration},
        {"home_recorded",home},{"confirmed_id",entry.first},
        {"distinct_source_observations",observations},{"marker_source_ns",marker_source},
        {"marker_add_receipt_ns",marker_receipt}};
    }
  } catch (const std::exception &) {return nullptr;}
  return nullptr;
}

bool offset_map_odom(const geometry_msgs::msg::TransformStamped & original,
  geometry_msgs::msg::TransformStamped & result)
{
  result = original;
  if (!valid(original) || original.header.frame_id != "map" || original.child_frame_id != "odom") {return false;}
  result.transform.translation.x += 0.8;
  return std::isfinite(result.transform.translation.x) &&
    std::abs(result.transform.translation.x-original.transform.translation.x-0.8) <= 1e-9;
}

int guard_self_test()
{
  size_t checks=0;Json names=Json::array();
  const auto check=[&](const std::string & name,bool value){
      ++checks;if(!value){throw std::runtime_error("guard self-test: "+name);}names.push_back(name);
    };
  const std::string id(64,'a');
  const Json configuration={{"event","configuration"},{"mode","smoke"},{"source_identity",id}};
  const Json home={{"event","home_recorded"},{"pose_source_ns",1000000000LL},
    {"home",{{"x",1.0},{"y",2.0},{"yaw",0.0}}}};
  const std::string events=configuration.dump()+"\n"+home.dump()+"\n";
  // Synthetic rows reproduce the exact source-pinned logger fields/order.
  // They are not sensor messages, actual observations or live positive proof.
  const std::string first="[INFO] [synthetic] [search]: Observation source=2.000000000 depth_dt_ms=0.000 age=0.250s support=100/100 map=(1.000,2.000,0.300) id=7 images=1 confirmed=no\n";
  const std::string second="[INFO] [synthetic] [search]: Observation source=3.000000000 depth_dt_ms=0.000 age=0.250s support=100/100 map=(1.010,2.010,0.300) id=7 images=2 confirmed=yes\n";
  const auto guard=[&](const std::string & e,const std::string & log,int64_t now=4000000000LL,
    int64_t marker_source=3000000000LL,int64_t receipt=3500000000LL,
    std::set<int> ids={7},bool verified=true){
      return evaluate_positive_guard(e,log,id,now,marker_source,receipt,ids,verified);
    };
  check("valid synthetic two-source case",!guard(events,first+second).is_null());
  auto changed=configuration;changed["source_identity"]=std::string(64,'b');
  check("wrong CID",guard(changed.dump()+"\n"+home.dump()+"\n",first+second).is_null());
  check("home absent",guard(configuration.dump()+"\n",first+second).is_null());
  changed=home;changed["home"]["x"]=nullptr;
  check("nonfinite-or-invalid JSON home",guard(configuration.dump()+"\n"+changed.dump()+"\n",first+second).is_null());
  check("one source claiming confirmation",guard(events,second).is_null());
  check("duplicate source cannot confirm",guard(events,second+second).is_null());
  changed=home;changed["pose_source_ns"]=0;
  check("zero home stamp",guard(configuration.dump()+"\n"+changed.dump()+"\n",first+second).is_null());
  check("wrong marker ID",guard(events,first+second,4000000000LL,3000000000LL,3500000000LL,{8}).is_null());
  check("unverified marker publisher",guard(events,first+second,4000000000LL,3000000000LL,3500000000LL,{7},false).is_null());
  check("stale marker",guard(events,first+second,9000000001LL,3000000000LL,3500000000LL).is_null());
  check("future marker",guard(events,first+second,4000000000LL,5000000000LL,3500000000LL).is_null());
  check("source expiry before mutation",guard(events,first+second,9000000001LL,9000000000LL,9000000000LL).is_null());
  check("prior epoch",guard(events+"{\"event\":\"epoch_invalidated\"}\n",first+second).is_null());
  check("malformed complete event line",guard("broken\n"+events,first+second).is_null());
  check("incomplete trailing event preserves prior proof",!guard(events+"{\"event\":",first+second).is_null());
  const auto replace=[](std::string value,const std::string & from,const std::string & to){
      const auto where=value.find(from);if(where==std::string::npos){throw std::runtime_error("fixture anchor");}value.replace(where,from.size(),to);return value;
    };
  check("forged count jump",guard(events,first+replace(second,"images=2","images=99")).is_null());
  check("nonfinite point",guard(events,first+replace(second,"map=(1.010","map=(nan")).is_null());
  check("nonfinite depth delta",guard(events,first+replace(second,"depth_dt_ms=0.000","depth_dt_ms=nan")).is_null());
  check("depth outside 20ms",guard(events,first+replace(second,"depth_dt_ms=0.000","depth_dt_ms=20.001")).is_null());
  check("insufficient depth pixels",guard(events,first+replace(second,"support=100/100","support=24/100")).is_null());
  check("insufficient depth fraction",guard(events,first+replace(second,"support=100/100","support=25/101")).is_null());
  check("numeric suffix forgery",guard(events,first+replace(second,"age=0.250s","age=0.250evils")).is_null());
  check("stale arrival age",guard(events,first+replace(second,"age=0.250s","age=5.001s")).is_null());
  check("bad source header",guard(events,first+replace(second,"source=3.000000000","source=0.000000000")).is_null());
  check("different person cannot combine",guard(events,first+replace(second,"id=7","id=8")).is_null());
  check("missing logger fields",guard(events,first+replace(second,"support=100/100 ","")).is_null());
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker marker;marker.header.frame_id="map";marker.header.stamp.sec=3;
  marker.ns="confirmed_people";marker.id=7;marker.action=visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w=1;markers.markers.push_back(marker);
  check("valid actual-schema marker",!marker_witness(markers,true,4000000000LL).is_null());
  auto bad=markers;bad.markers[0].header.frame_id="odom";
  check("bad marker frame",marker_witness(bad,true,4000000000LL).is_null());
  bad=markers;bad.markers[0].header.stamp.sec=0;
  check("zero marker source",marker_witness(bad,true,4000000000LL).is_null());
  bad=markers;bad.markers[0].pose.position.x=std::numeric_limits<double>::quiet_NaN();
  check("nonfinite marker position",marker_witness(bad,true,4000000000LL).is_null());
  bad=markers;bad.markers[0].pose.orientation.w=2;
  check("invalid marker quaternion",marker_witness(bad,true,4000000000LL).is_null());
  bad=markers;bad.markers.push_back(marker);
  check("duplicate marker IDs",marker_witness(bad,true,4000000000LL).is_null());
  check("stale marker source",marker_witness(markers,true,9000000001LL).is_null());
  check("unverified marker source",marker_witness(markers,false,4000000000LL).is_null());
  char pattern[]="/tmp/cse180-epoch-guard-selftest-XXXXXX";const char * made=mkdtemp(pattern);
  if(!made){throw std::runtime_error("mkdtemp");}
  const std::filesystem::path directory(made);
  const auto a=(directory/"events").string(),b=(directory/"log").string();
  check("new absolute paths",new_guard_paths(a,b));check("same paths rejected",!new_guard_paths(a,a));
  {std::ofstream exists(a);exists<<"synthetic\n";}
  check("existing file rejected",!new_guard_paths(a,b));check("relative path rejected",!new_guard_paths("relative",b));
  std::filesystem::remove(a);std::filesystem::create_symlink(directory/"missing",a);
  check("dangling symlink rejected",!new_guard_paths(a,b));std::filesystem::remove_all(directory);
  geometry_msgs::msg::TransformStamped transform, shifted;
  transform.header.frame_id="map";transform.child_frame_id="odom";transform.header.stamp.sec=3;
  transform.transform.rotation.w=1;transform.transform.translation.x=1;
  check("exact .8 offset",offset_map_odom(transform,shifted)&&std::abs(shifted.transform.translation.x-1.8)<1e-12);
  check("source stamp preserved",shifted.header.stamp==transform.header.stamp);
  check("rotation preserved",shifted.transform.rotation==transform.transform.rotation);
  transform.header.stamp.nanosec=1000000000;
  check("bad TF header rejected",!offset_map_odom(transform,shifted));
  std::cout<<Json({{"checks",checks},{"passed",true},{"synthetic_offline_only",true},
    {"ROS_initialized",false},{"live_capture_tested",false},{"names",names}}).dump()<<'\n';
  return 0;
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
    events_path_ = declare_parameter<std::string>("mission_events_path", "");
    search_log_ = declare_parameter<std::string>("search_log_path", "");
    if (!new_guard_paths(events_path_, search_log_))
    {throw std::runtime_error("Guard requires distinct absent NEW absolute mission event/log paths");}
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
    marker_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/people/markers", rclcpp::QoS(100).reliable().durability_volatile(),
      [this](const visualization_msgs::msg::MarkerArray & message, const rclcpp::MessageInfo & info) {
        marker(message, info);
      });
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
    if (injection_started_ && elapsed(injection_wall_) >= 2.0 && restored_amcl_ > 0) {return false;}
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
      {"guard_capability", "confirmed_prerequisite_guard_v1"},
      {"mission_events_path", events_path_}, {"search_log_path", search_log_},
      {"arming_prerequisite", arm_prerequisite_},
      {"injection_prerequisite", injection_prerequisite_},
      {"marker_snapshots", marker_rows_}, {"marker_snapshot_overflow", marker_overflow_},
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
      const std::string expected_type = topic == "/tf" ? "tf2_msgs/msg/TFMessage" : (topic == "/people/markers" ? "visualization_msgs/msg/MarkerArray" : "std_msgs/msg/String");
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
  // Proposal only: read fresh files owned by this same new mission. Never
  // manufacture a box, pose, confirmation or mission status.
  Json confirmed_prerequisite()
  {
    const auto outputs = get_publishers_info_by_topic("/validation/epoch_tf");
    if (outputs.size() != 1 || outputs.front().node_name() != get_name() ||
      outputs.front().node_namespace() != get_namespace()) {return nullptr;}
    try {
      if (!std::filesystem::is_regular_file(events_path_) ||
        !std::filesystem::is_regular_file(search_log_) ||
        std::filesystem::file_size(events_path_) > 8388608 ||
        std::filesystem::file_size(search_log_) > 8388608) {return nullptr;}
      std::ifstream event_file(events_path_), log_file(search_log_);
      const std::string events{std::istreambuf_iterator<char>(event_file),{}};
      const std::string log{std::istreambuf_iterator<char>(log_file),{}};
      const auto publishers = get_publishers_info_by_topic("/people/markers");
      const bool marker_verified = publishers.size()==1 && publishers.front().node_name()=="search" &&
        publishers.front().node_namespace()=="/" && publishers.front().topic_type()=="visualization_msgs/msg/MarkerArray" &&
        gid_text(publishers.front())==marker_provider_.value("gid","");
      auto proof = evaluate_positive_guard(events,log,identity_,now().nanoseconds(),
        marker_source_ns_,marker_receipt_ns_,marker_ids_,marker_verified);
      if (!proof.is_null()) {proof["marker_publisher"]=marker_provider_;proof["verified_at"]=receipt();}
      return proof;
    } catch (const std::exception &) {return nullptr;}
  }
  void marker(const visualization_msgs::msg::MarkerArray & message,
    const rclcpp::MessageInfo & info)
  {
    const bool verified_publisher = clock_ready_ &&
      verified("/people/markers","search",info,true,marker_provider_);
    const auto witness = marker_witness(message,verified_publisher,now().nanoseconds());
    if (witness.is_null()) {marker_ids_.clear();marker_source_ns_=marker_receipt_ns_=0;return;}
    marker_source_ns_=witness["source_ns"].get<int64_t>();
    const auto marker_arrival=receipt();marker_receipt_ns_=marker_arrival["sim_ns"].get<int64_t>();
    marker_ids_=witness["add_ids"].get<std::set<int>>();
    if (marker_rows_.size()<2000) {
      marker_rows_.push_back({{"receipt",marker_arrival},{"source_ns",marker_source_ns_},
        {"deleteall",witness["deleteall"]},{"add_ids",witness["add_ids"]},
        {"publisher",marker_provider_},{"after_injection_started",injection_started_}});
    } else {++marker_overflow_;}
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
      const auto prerequisite = confirmed_prerequisite();
      if (prerequisite.is_null()) {++rejections_["positive_home_prerequisite_not_observed"]; return;}
      arm_prerequisite_ = prerequisite;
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
        const auto prerequisite = confirmed_prerequisite();
        if (prerequisite.is_null()) {++rejections_["positive_home_prerequisite_expired"]; continue;}
        injection_prerequisite_ = prerequisite;
        injection_started_ = true; injection_wall_ = Steady::now(); injection_start_ = receipt();
      }
      if (!offset_map_odom(message.transforms[i], transform))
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
  std::string identity_, output_, clock_error_, events_path_, search_log_;
  Json arm_prerequisite_, injection_prerequisite_, marker_provider_;
  Json marker_rows_ = Json::array(); std::set<int> marker_ids_;
  int64_t marker_receipt_ns_ = 0, marker_source_ns_ = 0; size_t marker_overflow_ = 0;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr marker_;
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
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    try {return guard_self_test();}
    catch(const std::exception & error){std::cerr<<error.what()<<'\n';return 2;}
  }

  if (argc == 2 && std::string(argv[1]) == "--capabilities") {
    std::cout << Json({{"guard", "confirmed_prerequisite_guard_v1"},
        {"source_sha256", TF_EPOCH_FAULT_SOURCE_SHA}, {"ROS_initialized", false}}).dump() << '\n';
    return 0;
  }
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
