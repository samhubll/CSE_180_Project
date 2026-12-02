// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Validation recording only: no truth input, motion, TF or ROS publications.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <openssl/sha.h>
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace
{
using Json = nlohmann::json;
using Image = sensor_msgs::msg::Image;
using Array = vision_msgs::msg::Detection2DArray;
using Steady = std::chrono::steady_clock;
constexpr int64_t kHistoryNs = 8000000000LL;
constexpr uint64_t kHistoryBytes = 64ULL * 1024 * 1024;
constexpr std::size_t kHistoryFrames = 160;
constexpr std::size_t kPendingArrays = 40;
// Transport metadata only. History matching, warmup and recording gates below
// remain unchanged. Unknown RMW policy values are reported, never guessed.
Json qos_snapshot(const rclcpp::QoS & qos)
{
  const auto & profile = qos.get_rmw_qos_profile();
  const char * reliability = profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE ?
    "reliable" : profile.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT ?
    "best_effort" : "unknown_or_system_default";
  const char * durability = profile.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE ?
    "volatile" : profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL ?
    "transient_local" : "unknown_or_system_default";
  const char * history = profile.history == RMW_QOS_POLICY_HISTORY_KEEP_LAST ?
    "keep_last" : profile.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL ?
    "keep_all" : "unknown_or_system_default";
  return {{"reliability", reliability}, {"durability", durability}, {"history", history},
    {"depth", profile.depth}, {"reliability_policy", static_cast<int>(profile.reliability)},
    {"durability_policy", static_cast<int>(profile.durability)},
    {"history_policy", static_cast<int>(profile.history)},
    {"deadline", {{"sec", profile.deadline.sec}, {"nsec", profile.deadline.nsec}}},
    {"lifespan", {{"sec", profile.lifespan.sec}, {"nsec", profile.lifespan.nsec}}},
    {"liveliness_policy", static_cast<int>(profile.liveliness)},
    {"liveliness_lease_duration", {{"sec", profile.liveliness_lease_duration.sec},
      {"nsec", profile.liveliness_lease_duration.nsec}}},
    {"avoid_ros_namespace_conventions", profile.avoid_ros_namespace_conventions}};
}
volatile std::sig_atomic_t interrupted = 0;
void stop_requested(int signal) {interrupted = signal;}
int64_t stamp(const std_msgs::msg::Header & header)
{
  if (header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000U) {return 0;}
  return int64_t(header.stamp.sec) * 1000000000LL + header.stamp.nanosec;
}
bool valid_header(const std_msgs::msg::Header & h)
{return stamp(h) > 0 && !h.frame_id.empty() && h.frame_id.size() <= 256;}
bool same_header(const std_msgs::msg::Header & a, const std_msgs::msg::Header & b)
{
  return valid_header(a) && valid_header(b) && stamp(a) == stamp(b) && a.frame_id == b.frame_id;
}
bool identity_valid(const std::string & s)
{
  return s.size() == 64 && std::all_of(s.begin(), s.end(), [](char c) {
      return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');});
}
bool valid_rgb(const Image & image)
{
  const uint64_t required = uint64_t(image.step) * image.height;
  return valid_header(image.header) && image.encoding == "rgb8" && image.width > 0 &&
         image.height > 0 && image.width <= 4096 && image.height <= 4096 &&
         image.step >= uint64_t(image.width) * 3 && required == image.data.size() &&
         required <= 4ULL * 1024 * 1024;
}
bool valid_array(const Array & array)
{
  if (!valid_header(array.header) || array.detections.size() > 256) {return false;}
  for (const auto & box : array.detections) {
    if (!same_header(array.header, box.header) || box.id.size() > 256 ||
      box.results.empty() || box.results.size() > 16 ||
      !std::isfinite(box.bbox.center.position.x) || !std::isfinite(box.bbox.center.position.y) ||
      !std::isfinite(box.bbox.center.theta) ||
      !std::isfinite(box.bbox.size_x) || !std::isfinite(box.bbox.size_y) ||
      box.bbox.size_x <= 0 || box.bbox.size_y <= 0) {return false;}
    for (const auto & result : box.results) {
      const auto & h = result.hypothesis;
      if (h.class_id.empty() || h.class_id.size() > 128 ||
        !std::isfinite(h.score) || h.score < 0 || h.score > 1) {return false;}
    }
  }
  return true;
}
bool within_budget(int64_t frames, int64_t bytes, uint64_t next, int64_t maximum, int64_t limit)
{
  return frames >= 0 && bytes >= 0 && maximum > 0 && limit > 0 && frames < maximum &&
         bytes <= limit && next <= uint64_t(limit - bytes);
}
std::string terminal_status(const Json & value, const std::string & identity)
{
  if (value.at("source_identity") != identity || !value.at("schema_version").is_number_integer() ||
    value.at("schema_version") != 1) {throw std::runtime_error("mission_identity_or_schema_mismatch");}
  const auto status = value.at("status").get<std::string>();
  return status == "completed" || status == "failed" || status == "cancelled" ? status : "";
}
std::string recording_status(bool complete, bool signal, bool budget, bool fault, bool drops,
  int64_t images, bool terminal)
{
  if (signal) {return "partial_signal";}
  if (fault) {return "recording_fault";}
  if (budget) {return "partial_budget";}
  if (!complete) {return "partial_waiting_for_mission";}
  if (drops) {return "partial_inputs";}
  if (images == 0) {return "complete_without_captured_images";}
  return terminal ? "complete_after_matching_terminal" : "complete_duration_window";
}
struct SourceWarmup
{
  double seconds = 7;
  int64_t first_clock = 0, cutoff = 0, first_excluded = 0, last_excluded = 0;
  uint64_t excluded = 0, excluded_empty = 0, excluded_nonempty = 0;
  static bool valid(double value) {return std::isfinite(value) && value >= 0 && value <= 10;}
  void observe(int64_t current)
  {
    if (current <= 0 || first_clock) {return;}
    if (!valid(seconds)) {throw std::runtime_error("Invalid source warmup");}
    const auto delay = static_cast<int64_t>(std::llround(seconds * 1000000000.0));
    if (current > std::numeric_limits<int64_t>::max() - delay) {throw std::runtime_error("Warmup cutoff overflow");}
    first_clock = current; cutoff = current + delay;
  }
  bool exclude(int64_t source, bool empty)
  {
    if (first_clock <= 0 || source <= 0 || source >= cutoff) {return false;}
    if (!excluded) {first_excluded = source;}
    last_excluded = source; ++excluded;
    if (empty) {++excluded_empty;} else {++excluded_nonempty;}
    return true;
  }
};
std::string sha256(const unsigned char * bytes, std::size_t size)
{
  std::array<unsigned char, SHA256_DIGEST_LENGTH> digest;
  SHA256(bytes, size, digest.data());
  std::ostringstream out; out << std::hex << std::setfill('0');
  for (unsigned char value : digest) {out << std::setw(2) << unsigned(value);}
  return out.str();
}
std::vector<unsigned char> ppm(const Image & image)
{
  if (!valid_rgb(image)) {throw std::runtime_error("Invalid RGB layout");}
  const std::string header = "P6\n" + std::to_string(image.width) + " " +
    std::to_string(image.height) + "\n255\n";
  std::vector<unsigned char> result(header.begin(), header.end());
  result.reserve(header.size() + uint64_t(image.width) * image.height * 3);
  for (uint32_t row = 0; row < image.height; ++row) {
    const auto first = image.data.begin() + uint64_t(row) * image.step;
    result.insert(result.end(), first, first + uint64_t(image.width) * 3);
  }
  return result;
}
void write_new(const std::filesystem::path & path, const unsigned char * data, std::size_t size)
{
  const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
  if (fd < 0) {throw std::runtime_error("Cannot create new file: " + path.string());}
  std::size_t written = 0;
  while (written < size) {
    const auto n = write(fd, data + written, size - written);
    if (n < 0 && errno == EINTR) {continue;}
    if (n <= 0) {close(fd); throw std::runtime_error("Image write failed");}
    written += static_cast<std::size_t>(n);
  }
  if (close(fd) != 0) {throw std::runtime_error("Image close failed");}
}
struct History
{
  enum class Added {in_order, reordered, identical_duplicate, conflict, invalid, future, stale, deferred, future_capacity};
  std::deque<Image::ConstSharedPtr> frames;
  uint64_t bytes = 0;
  int64_t newest = 0;
  std::map<std::string, uint64_t> evictions;
  void trim(int64_t now)
  {
    while (!frames.empty() && (frames.size() > kHistoryFrames || bytes > kHistoryBytes ||
      now - stamp(frames.front()->header) > kHistoryNs))
    {
      if (now - stamp(frames.front()->header) > kHistoryNs) {++evictions["age"];}
      else if (frames.size() > kHistoryFrames) {++evictions["frame_bound"];}
      else {++evictions["byte_bound"];}
      bytes -= frames.front()->data.size(); frames.pop_front();
    }
  }
  Added add(Image::ConstSharedPtr image, int64_t now)
  {
    if (!image || !valid_rgb(*image) || now <= 0) {return Added::invalid;}
    const auto source = stamp(image->header);
    if (source > now + 100000000LL) {return Added::future;}
    if (now - source > kHistoryNs) {return Added::stale;}
    trim(now);
    for (auto it = frames.begin(); it != frames.end(); ++it) {
      if (!same_header(image->header, (*it)->header)) {continue;}
      const auto & old = **it;
      if (old.width == image->width && old.height == image->height &&
        old.step == image->step && old.encoding == image->encoding &&
        old.is_bigendian == image->is_bigendian && old.data == image->data)
      {return Added::identical_duplicate;}
      // Neither conflicting image is safe to match. Capture fails immediately
      // after this result, including when an earlier copy was already saved.
      bytes -= old.data.size(); frames.erase(it); return Added::conflict;
    }
    const bool reordered = source < newest;
    newest = std::max(newest, source);
    const auto place = std::upper_bound(frames.begin(), frames.end(), source,
      [](int64_t time, const Image::ConstSharedPtr & old) {return time < stamp(old->header);});
    bytes += image->data.size(); frames.insert(place, std::move(image)); trim(now);
    return reordered ? Added::reordered : Added::in_order;
  }
  Image::ConstSharedPtr find(const std_msgs::msg::Header & header) const
  {
    for (const auto & image : frames) {if (same_header(header, image->header)) {return image;}}
    return {};
  }
};
// Clock callback order can lag RGB callbacks. Future images remain quarantined:
// no find()/matching access until the local clock has reached the source stamp.
struct ClockHistory : History
{
  struct Waiting {Image::ConstSharedPtr image; double wall;};
  struct Rejection {std::string reason; int64_t source;};
  std::deque<Waiting> waiting;
  uint64_t waiting_bytes = 0, deferred_received = 0;
  std::size_t high_water_frames = 0;
  uint64_t high_water_bytes = 0;
  std::map<std::string, uint64_t> decisions;
  static bool same_payload(const Image & a, const Image & b)
  {
    return a.width == b.width && a.height == b.height && a.step == b.step &&
      a.encoding == b.encoding && a.is_bigendian == b.is_bigendian && a.data == b.data;
  }
  void shared_bound()
  {
    while (!frames.empty() && (frames.size() + waiting.size() > kHistoryFrames ||
      bytes + waiting_bytes > kHistoryBytes))
    {
      ++evictions[frames.size() + waiting.size() > kHistoryFrames ?
        "shared_frame_bound" : "shared_byte_bound"];
      bytes -= frames.front()->data.size(); frames.pop_front();
    }
    high_water_frames = std::max(high_water_frames, frames.size() + waiting.size());
    high_water_bytes = std::max(high_water_bytes, bytes + waiting_bytes);
  }
  Added add(Image::ConstSharedPtr image, int64_t current, double wall)
  {
    if (!image || !valid_rgb(*image) || current <= 0 || !std::isfinite(wall) || wall < 0) {
      return Added::invalid;
    }
    trim(current);
    const auto source = stamp(image->header);
    if (current - source > kHistoryNs) {return Added::stale;}
    for (auto it = waiting.begin(); it != waiting.end(); ++it) {
      if (!same_header(image->header, it->image->header)) {continue;}
      if (same_payload(*image, *it->image)) {return Added::identical_duplicate;}
      waiting_bytes -= it->image->data.size(); waiting.erase(it);
      ++decisions["conflicting_duplicate_removed"]; return Added::conflict;
    }
    if (source <= current + 100000000LL) {
      const auto result = History::add(std::move(image), current); shared_bound(); return result;
    }
    // Even deferred duplicate headers must have unambiguous content.
    for (auto it = frames.begin(); it != frames.end(); ++it) {
      if (!same_header(image->header, (*it)->header)) {continue;}
      if (same_payload(*image, **it)) {return Added::identical_duplicate;}
      bytes -= (*it)->data.size(); frames.erase(it); return Added::conflict;
    }
    if (frames.size() + waiting.size() >= kHistoryFrames ||
      image->data.size() > kHistoryBytes - bytes - waiting_bytes) {return Added::future_capacity;}
    waiting_bytes += image->data.size(); waiting.push_back({std::move(image), wall});
    ++deferred_received; shared_bound(); return Added::deferred;
  }
  std::vector<Rejection> advance(int64_t current, double wall)
  {
    std::vector<Rejection> rejected;
    trim(current);
    for (auto it = waiting.begin(); it != waiting.end();) {
      const auto source = stamp(it->image->header);
      std::string reason;
      if (!std::isfinite(wall) || wall < it->wall) {reason = "rgb_future_invalid_wait_clock";}
      else if (wall - it->wall > 5) {reason = "rgb_future_clock_wait_expired";}
      else if (current - source > kHistoryNs) {reason = "rgb_future_became_stale";}
      else if (current < source) {++it; continue;}
      if (!reason.empty()) {++decisions[reason]; rejected.push_back({reason, source});}
      else {
        // Never use the 100-ms admission margin to release a deferred image.
        const auto result = History::add(it->image, current);
        if (result == Added::in_order) {++decisions["promoted_in_order"];}
        else if (result == Added::reordered) {++decisions["promoted_out_of_order"];}
        else if (result == Added::identical_duplicate) {++decisions["promoted_identical_duplicate"];}
        else {
          reason = result == Added::conflict ? "rgb_same_header_conflicting_content" :
            "rgb_future_promotion_rejected";
          ++decisions[reason]; rejected.push_back({reason, source});
        }
      }
      waiting_bytes -= it->image->data.size(); it = waiting.erase(it); shared_bound();
    }
    return rejected;
  }
  std::vector<Rejection> finish_waiting()
  {
    std::vector<Rejection> rejected;
    for (const auto & item : waiting) {
      ++decisions["pending_at_end_rejected"];
      rejected.push_back({"rgb_future_pending_at_end", stamp(item.image->header)});
    }
    waiting.clear(); waiting_bytes = 0; return rejected;
  }
  bool accounted() const
  {
    uint64_t finalized = 0; for (const auto & d : decisions) {finalized += d.second;}
    return deferred_received == finalized + waiting.size();
  }
};
rclcpp::NodeOptions readonly_options()
{
  rclcpp::NodeOptions options;
  options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)
    .parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  return options;
}
class Capture : public rclcpp::Node
{
public:
  Capture() : Node("validation_source_image_capture", readonly_options()), began_(Steady::now())
  {
    const bool ack = declare_parameter<bool>("acknowledge_validation", false);
    identity_ = declare_parameter<std::string>("source_identity", "");
    output_ = declare_parameter<std::string>("output_directory", "");
    mission_ = declare_parameter<std::string>("mission_result_path", "");
    duration_ = declare_parameter<double>("duration_wall_sec", 7200);
    warmup_.seconds = declare_parameter<double>("warmup_sim_sec", 7);
    tail_ = declare_parameter<double>("post_mission_tail_wall_sec", 1);
    maximum_ = declare_parameter<int64_t>("maximum_images", 1000);
    limit_ = declare_parameter<int64_t>("maximum_capture_bytes", 268435456);
    const auto rgb = declare_parameter<std::string>("rgb_topic", "/rgbd_camera/image");
    const auto detections = declare_parameter<std::string>("detections_topic", "/people/detections");
    capture_empty_ = declare_parameter<bool>("capture_empty_arrays", false);
    if (!ack || !get_parameter("use_sim_time").as_bool() || !identity_valid(identity_) ||
      output_.empty() || !std::filesystem::path(output_).is_absolute() ||
      !std::isfinite(duration_) || duration_ < 3 || duration_ > 21600 || !SourceWarmup::valid(warmup_.seconds) ||
      !std::isfinite(tail_) || tail_ < 0 || tail_ > 10 || maximum_ < 1 || maximum_ > 10000 ||
      limit_ < 1024 || limit_ > 2147483648LL || rgb.empty() || detections.empty() ||
      (!mission_.empty() && (!std::filesystem::path(mission_).is_absolute() ||
      std::filesystem::exists(mission_)))) {throw std::runtime_error("Invalid validation parameters/new paths");}
    std::filesystem::create_directories(std::filesystem::path(output_).parent_path());
    if (!std::filesystem::create_directory(output_)) {throw std::runtime_error("Output directory already exists");}
    std::filesystem::create_directory(std::filesystem::path(output_) / "images");
    records_.open(std::filesystem::path(output_) / "frames.jsonl");
    if (!records_) {throw std::runtime_error("Cannot open frames.jsonl");}
    rgb_sub_ = create_subscription<Image>(rgb, rclcpp::QoS(50).reliable().durability_volatile(),
      [this](Image::ConstSharedPtr image) {
        ++rgb_received_; const auto source = stamp(image->header); const auto current = now().nanoseconds();
        warmup_.observe(current);
        if (!valid_rgb(*image)) {drop("invalid_rgb", source); ++rgb_outcomes_["invalid"]; return;}
        if (current <= 0) {++warmup_clock_; ++rgb_outcomes_["warmup_clock_skip"]; return;}
        const auto added = history_.add(std::move(image), current, wall());
        switch (added) {
          case History::Added::in_order: ++rgb_outcomes_["accepted_in_order"]; break;
          case History::Added::reordered: ++rgb_outcomes_["accepted_out_of_order"]; break;
          case History::Added::identical_duplicate: ++rgb_outcomes_["identical_duplicate_ignored"]; break;
          case History::Added::conflict:
            ++rgb_outcomes_["conflicting_duplicate_rejected"];
            drop("rgb_same_header_conflicting_content", source);
            fault_ = "rgb_same_header_conflicting_content"; break;
          case History::Added::deferred:
            ++rgb_outcomes_["deferred_waiting_for_clock"]; break;
          case History::Added::future_capacity:
            ++rgb_outcomes_["future_capacity_rejected"]; drop("rgb_future_shared_capacity", source); break;
          case History::Added::future:

            ++rgb_outcomes_["future_rejected"]; drop("rgb_future_beyond_100ms", source); break;
          case History::Added::stale:
            ++rgb_outcomes_["stale_rejected"]; drop("rgb_stale_beyond_history", source); break;
          case History::Added::invalid:
            ++rgb_outcomes_["invalid"]; drop("invalid_rgb", source); break;
        }
      });
    detection_sub_ = create_subscription<Array>(detections, rclcpp::QoS(10).reliable(),
      [this](Array::ConstSharedPtr array) {
        ++arrays_received_; const auto source = stamp(array->header); const auto current = now().nanoseconds();
        warmup_.observe(current);
        if (!valid_array(*array)) {drop("invalid_detection_array_or_box_header", source); return;}
        if (current <= 0) {++warmup_clock_; return;}
        if (warmup_.exclude(source, array->detections.empty())) {return;}
        if (source > current + 100000000LL) {drop("detection_future_beyond_100ms", source); return;}
        if (current - source > kHistoryNs) {drop("detection_stale_beyond_history", source); return;}
        if (source == newest_array_) {drop("detection_duplicate_source", source); return;}
        if (source < newest_array_) {drop("detection_reordered_source", source); return;}
        newest_array_ = source;
        if (array->detections.empty()) {++empty_arrays_; if (!capture_empty_) {return;}}
        else {++nonempty_arrays_;}
        if (pending_.size() >= kPendingArrays) {drop("pending_capacity", stamp(pending_.front().array->header)); pending_.pop_front();}
        pending_.push_back({std::move(array), current, wall()});
      });
    profile_ = {{"rgb_topic", rgb}, {"detections_topic", detections}, {"history_sim_sec", 8},
      {"history_maximum_frames", 160}, {"history_maximum_bytes", kHistoryBytes},
      {"maximum_pending_arrays", kPendingArrays}, {"pending_wall_timeout_sec", 5},
      {"maximum_images", maximum_}, {"maximum_capture_bytes", limit_},
      {"duration_wall_sec", duration_}, {"post_mission_tail_wall_sec", tail_},
      {"capture_empty_arrays", capture_empty_},
      {"warmup_sim_sec", warmup_.seconds},
      {"warmup_policy", "RGB caching active; valid arrays with source < first positive observed clock + warmup excluded"},
      {"accepted_encoding", "rgb8"}, {"maximum_rgb_payload_bytes", 4194304},
      {"RGB_matching", "exact nonzero source stamp and frame; no nearest/latest fallback"},
      {"RGB_cache_order", "sorted source time; unique in-window late arrivals accepted"},
      {"RGB_future_policy", "quarantine >100ms future until local clock >= source; no matching before release; reject after >5 wall seconds"},
      {"RGB_shared_cache_caps", "ready plus quarantined RGB:160 frames/64MiB;8simsec ready history unchanged"},
      {"RGB_duplicate_scope", "retained headers only; identical content ignored, conflicting content fails recording"},
      {"detection_source_order", "strictly increasing; v1 acceptance policy retained"}};
    std::cout << "Source-image recorder armed; no motion or publications; " << output_ << std::endl;
  }
  bool tick()
  {
    const auto current = now().nanoseconds();
    warmup_.observe(current);
    if (current > last_clock_) {++clock_progressions_; if (!first_clock_) {first_clock_ = current;}}
    if (last_clock_ > 0 && current < last_clock_) {fault_ = "simulation_clock_rewind";}
    last_clock_ = current; history_.trim(current);
    if (!fault_.empty()) {return false;}
    for (const auto & rejection : history_.advance(current, wall())) {
      drop(rejection.reason, rejection.source);
      if (rejection.reason == "rgb_same_header_conflicting_content") {fault_ = rejection.reason;}
    }
    if (!fault_.empty()) {return false;}
    for (auto it = pending_.begin(); it != pending_.end();) {
      const auto source = stamp(it->array->header);
      const auto image = history_.find(it->array->header);
      if (image && current >= source) {
        try {save(*image, *it);} catch (const std::exception & error) {fault_ = error.what(); return false;}
        it = pending_.erase(it);
      }
      else if (current - source > kHistoryNs || wall() - it->arrival_wall > 5) {
        drop("missing_exact_rgb_history", source); it = pending_.erase(it);
      } else {
        // Selected arrays arrive in increasing source order. Wait for the
        // oldest exact RGB (or its bounded rejection) before writing later
        // sources, so a late RGB cannot reorder the saved evidence stream.
        break;
      }
    }
    if (!mission_.empty() && !terminal_ && std::filesystem::exists(mission_)) {
      try {
        if (std::filesystem::file_size(mission_) > 67108864) {
          fault_ = "mission_result_exceeds_64MiB"; return false;
        }
        Json value; std::ifstream(mission_) >> value;
        try {mission_terminal_ = terminal_status(value, identity_);}
        catch (const std::exception & error) {fault_ = error.what();}
        if (!mission_terminal_.empty()) {terminal_ = true; terminal_wall_ = wall();}
      } catch (const std::exception &) {
        if (mission_file_seen_wall_ < 0) {mission_file_seen_wall_ = wall();}
        ++mission_parse_retries_;
        if (wall() - mission_file_seen_wall_ > 3) {fault_ = "mission_JSON_unreadable_after_three_wall_seconds";}
      }
    }
    if (!fault_.empty()) {return false;}
    if (terminal_ && wall() - terminal_wall_ >= tail_) {completed_ = true; end_reason_ = "matching_new_mission_terminal_and_wall_tail"; return false;}
    if (wall() >= duration_) {completed_ = mission_.empty(); end_reason_ = "wall_duration_reached"; return false;}
    return true;
  }
  int finish()
  {
    if (interrupted) {end_reason_ = "interrupted_signal";}
    else if (!fault_.empty()) {end_reason_ = "recording_fault";}
    const auto future_pending_at_finish = history_.waiting.size();
    for (const auto & rejection : history_.finish_waiting()) {drop(rejection.reason, rejection.source);}
    for (const auto & item : pending_) {drop("pending_at_end", stamp(item.array->header));}

    records_.flush(); records_.close();
    uint64_t accounted_rgb = 0;
    for (const auto & item : rgb_outcomes_) {accounted_rgb += item.second;}
    const bool pass = completed_ && !interrupted && fault_.empty() && !budget_exhausted_ &&
      drops_.empty() && captured_ > 0 && clock_progressions_ >= 2 && records_.good() &&
      accounted_rgb == rgb_received_ && history_.accounted() && future_pending_at_finish == 0;
    Json result = {{"schema_version", 1}, {"recorder_protocol_version", 5}, {"tool", "source_image_capture"},
      {"collector_source_sha256", SOURCE_IMAGE_CAPTURE_SHA}, {"source_context_identity", identity_},
      {"RGB_subscription_qos", {
        {"requested", qos_snapshot(rclcpp::QoS(50).reliable().durability_volatile())},
        {"actual", qos_snapshot(rgb_sub_->get_actual_qos())},
        {"actual_source", "rclcpp::SubscriptionBase::get_actual_qos"},
        {"scope", "RGB transport only; does not assert zero input loss"}}},
      {"use_sim_time", true}, {"acknowledge_validation", true}, {"read_only", true},
      {"truth_or_target_count_input", false}, {"motion_or_publications", false}, {"profile", profile_},
      {"collection_completed", completed_ && !interrupted}, {"interrupted", bool(interrupted)},
      {"interruption_signal", int(interrupted)}, {"end_reason", end_reason_}, {"fault", fault_},
      {"recording_only_pass", pass}, {"recognition_or_reliability_pass_claimed", false},
      {"recording_status", recording_status(completed_, interrupted != 0, budget_exhausted_,
          !fault_.empty(), !drops_.empty(), captured_, terminal_)},
      {"mission_result_path", mission_}, {"matching_mission_terminal_seen", terminal_},
      {"mission_terminal_status", mission_terminal_}, {"mission_parse_retries", mission_parse_retries_},
      {"wall_duration_sec", wall()}, {"first_clock_ns", first_clock_}, {"last_clock_ns", last_clock_},
      {"clock_progressions", clock_progressions_}, {"rgb_received", rgb_received_},
      {"rgb_dispositions", rgb_outcomes_}, {"rgb_dispositions_accounted", accounted_rgb == rgb_received_},
      {"future_rgb_deferred_received", history_.deferred_received},
      {"future_rgb_decisions", history_.decisions}, {"future_rgb_outcomes_accounted", history_.accounted()},
      {"future_rgb_pending_at_finish", future_pending_at_finish},
      {"future_rgb_retained_after_finalization", history_.waiting.size()},
      {"rgb_shared_high_water_frames", history_.high_water_frames},
      {"rgb_shared_high_water_bytes", history_.high_water_bytes},
      {"rgb_history_retained_frames", history_.frames.size()},

      {"rgb_history_retained_bytes", history_.bytes}, {"rgb_history_evictions", history_.evictions},
      {"arrays_received", arrays_received_}, {"empty_arrays", empty_arrays_},
      {"nonempty_arrays", nonempty_arrays_}, {"captured_images", captured_}, {"capture_bytes", bytes_},
      {"captured_empty_images", captured_empty_}, {"captured_nonempty_images", captured_ - captured_empty_},
      {"budget_exhausted", budget_exhausted_}, {"dropped_by_reason", drops_},
      {"warmup_sim_sec", warmup_.seconds}, {"warmup_first_positive_clock_ns", warmup_.first_clock},
      {"warmup_source_cutoff_ns", warmup_.cutoff}, {"warmup_rgb_caching_active", true},
      {"warmup_excluded_array_callbacks", warmup_.excluded},
      {"warmup_excluded_empty_array_callbacks", warmup_.excluded_empty},
      {"warmup_excluded_nonempty_array_callbacks", warmup_.excluded_nonempty},
      {"warmup_first_excluded_source_ns", warmup_.first_excluded},
      {"warmup_last_excluded_source_ns", warmup_.last_excluded},
      {"warmup_excluded_timestamp_order", "first/last received excluded callbacks, not distinct-image counts"},
      {"warmup_scope", "Predeclared startup source exclusion only; no post-cutoff missing RGB is excused"},
      {"last_drop_source_ns_by_reason", last_drop_source_}, {"clock_warmup_skips", warmup_clock_},
      {"first_captured_source_ns", first_capture_}, {"last_captured_source_ns", last_capture_},
      {"hashing", "Per-PPM SHA256 in frames.jsonl; independently run sha256sum frames.jsonl manifest.json images/*.ppm"}};
    const auto text = result.dump(2) + "\n";
    write_new(std::filesystem::path(output_) / "manifest.json",
      reinterpret_cast<const unsigned char *>(text.data()), text.size());
    std::cout << result.dump() << std::endl; return pass ? 0 : 1;
  }
private:
  struct Pending {Array::ConstSharedPtr array; int64_t arrival_ns; double arrival_wall;};
  double wall() const {return std::chrono::duration<double>(Steady::now() - began_).count();}
  void drop(const std::string & reason, int64_t source) {++drops_[reason]; last_drop_source_[reason] = source;}
  void save(const Image & image, const Pending & item)
  {
    const auto source = stamp(item.array->header);
    if (budget_exhausted_) {drop("capture_frame_or_byte_budget", source); return;}
    if (captured_sources_.count(source)) {drop("duplicate_captured_source", source); return;}
    const bool empty = item.array->detections.empty();
    const auto bytes = ppm(image); const std::string name =
      std::string("images/source_") + (empty ? "empty_" : "nonempty_") + std::to_string(source) + ".ppm";
    Json boxes = Json::array();
    for (const auto & box : item.array->detections) {
      Json hypotheses = Json::array();
      for (const auto & result : box.results) {hypotheses.push_back({{"class_id", result.hypothesis.class_id}, {"score", result.hypothesis.score}});}
      boxes.push_back({{"frame", box.header.frame_id}, {"source_ns", stamp(box.header)},
        {"center_x", box.bbox.center.position.x}, {"center_y", box.bbox.center.position.y},
        {"theta", box.bbox.center.theta},
        {"size_x", box.bbox.size_x}, {"size_y", box.bbox.size_y}, {"hypotheses", hypotheses}});
    }
    Json row = {{"source_ns", source}, {"array_source_ns", stamp(item.array->header)},
      {"source_context_identity", identity_}, {"frame", image.header.frame_id}, {"array_frame", item.array->header.frame_id},
      {"empty_detection_array", empty}, {"capture_empty_arrays_policy", capture_empty_},
      {"width", image.width}, {"height", image.height}, {"encoding", image.encoding}, {"step", image.step},
      {"is_bigendian", image.is_bigendian},
      {"arrival_clock_ns", item.arrival_ns}, {"arrival_wall_sec", item.arrival_wall},
      {"arrival_latency_sim_sec", (item.arrival_ns - source) * 1e-9},
      {"saved_clock_ns", now().nanoseconds()}, {"exact_header_match", true},
      {"file", name}, {"ppm_sha256", sha256(bytes.data(), bytes.size())}, {"ppm_bytes", bytes.size()}, {"boxes", boxes}};
    const auto text = row.dump() + "\n";
    if (!within_budget(captured_, bytes_, bytes.size() + text.size(), maximum_, limit_)) {
      budget_exhausted_ = true; drop("capture_frame_or_byte_budget", source); return;
    }
    write_new(std::filesystem::path(output_) / name, bytes.data(), bytes.size());
    records_ << text; records_.flush(); if (!records_) {throw std::runtime_error("JSONL write failed");}
    bytes_ += bytes.size() + text.size(); ++captured_; captured_sources_.insert(source);
    if (empty) {++captured_empty_;}
    if (!first_capture_) {first_capture_ = source;} last_capture_ = source;
  }
  Steady::time_point began_; ClockHistory history_; SourceWarmup warmup_; std::deque<Pending> pending_;
  std::set<int64_t> captured_sources_; std::ofstream records_; Json profile_;
  std::string identity_, output_, mission_, fault_, end_reason_, mission_terminal_;
  double duration_ = 7200, tail_ = 1, terminal_wall_ = 0, mission_file_seen_wall_ = -1;
  int64_t maximum_ = 1000, limit_ = 268435456, captured_ = 0, captured_empty_ = 0, bytes_ = 0;
  int64_t newest_array_ = 0, first_clock_ = 0, last_clock_ = 0, first_capture_ = 0, last_capture_ = 0;
  uint64_t rgb_received_ = 0, arrays_received_ = 0, empty_arrays_ = 0, nonempty_arrays_ = 0;
  uint64_t warmup_clock_ = 0, clock_progressions_ = 0, mission_parse_retries_ = 0;
  bool completed_ = false, terminal_ = false, budget_exhausted_ = false, capture_empty_ = false;
  std::map<std::string, uint64_t> drops_; std::map<std::string, int64_t> last_drop_source_;
  std::map<std::string, uint64_t> rgb_outcomes_;
  rclcpp::Subscription<Image>::SharedPtr rgb_sub_; rclcpp::Subscription<Array>::SharedPtr detection_sub_;
};
int self_test()
{
  int checks = 0; const auto check = [&checks](bool value) {++checks; if (!value) {throw std::runtime_error("self-test " + std::to_string(checks));}};
  auto image = std::make_shared<Image>(); image->header.stamp.sec = 10; image->header.frame_id = "optical";
  image->encoding = "rgb8"; image->width = 1; image->height = 2; image->step = 4; image->data = {1,2,3,99,4,5,6,98};
  check(valid_rgb(*image)); const auto data = ppm(*image); check(data.size() == 17 && data[data.size()-1] == 6);
  check(sha256(reinterpret_cast<const unsigned char *>("abc"), 3) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  History history; history.add(image, 10000000000LL); check(bool(history.find(image->header)));
  auto wrong = image->header; wrong.stamp.nanosec = 1; check(!history.find(wrong)); wrong = image->header; wrong.frame_id = "other"; check(!history.find(wrong));
  history.trim(18000000001LL); check(history.frames.empty() && history.bytes == 0);
  History frame_bound;
  for (int i = 0; i < 161; ++i) {
    auto distinct = std::make_shared<Image>(*image); distinct->header.stamp.nanosec = i * 1000000U;
    frame_bound.add(distinct, 10200000000LL);
  }
  check(frame_bound.frames.size() == 160 && frame_bound.evictions["frame_bound"] == 1);
  check(stamp(frame_bound.frames.front()->header) == 10001000000LL);
  auto padded = std::make_shared<Image>(*image); padded->height = 1; padded->step = 4194304; padded->data.resize(padded->step);
  History byte_bound;
  for (int i = 0; i < 17; ++i) {
    auto distinct = std::make_shared<Image>(*padded); distinct->header.stamp.nanosec = i * 1000000U;
    byte_bound.add(distinct, 10100000000LL);
  }
  check(byte_bound.bytes == kHistoryBytes && byte_bound.frames.size() == 16 && byte_bound.evictions["byte_bound"] == 1);
  History late;
  auto newer = std::make_shared<Image>(*image); newer->header.stamp.sec = 11;
  auto delayed = std::make_shared<Image>(*image); delayed->header.stamp.nanosec = 500000000;
  check(late.add(newer, 11000000000LL) == History::Added::in_order);
  check(!late.find(delayed->header));
  check(late.add(delayed, 11100000000LL) == History::Added::reordered);
  check(late.find(delayed->header) == delayed && late.frames.front() == delayed && late.frames.back() == newer);
  const auto retained_bytes = late.bytes;
  check(late.add(std::make_shared<Image>(*delayed), 11100000000LL) == History::Added::identical_duplicate);
  check(late.frames.size() == 2 && late.bytes == retained_bytes);
  auto conflict = std::make_shared<Image>(*delayed); conflict->data[0] ^= 1;
  check(late.add(conflict, 11100000000LL) == History::Added::conflict);
  check(!late.find(delayed->header) && late.frames.size() == 1 && late.bytes == newer->data.size());
  History layout_conflict; layout_conflict.add(image, 10000000000LL);
  auto layout = std::make_shared<Image>(*image); layout->is_bigendian = !layout->is_bigendian;
  check(layout_conflict.add(layout, 10000000000LL) == History::Added::conflict);
  History boundary;
  check(boundary.add(image, 18000000000LL) == History::Added::in_order);
  check(boundary.add(image, 18000000001LL) == History::Added::stale);
  auto future = std::make_shared<Image>(*image); future->header.stamp.nanosec = 100000000;
  check(boundary.add(future, 10000000000LL) == History::Added::in_order);
  future = std::make_shared<Image>(*future); ++future->header.stamp.nanosec;
  check(boundary.add(future, 10000000000LL) == History::Added::future);
  check(boundary.add({}, 10000000000LL) == History::Added::invalid);
  late.trim(19000000001LL); check(late.frames.empty() && late.bytes == 0 && late.evictions["age"] == 1);
  History descending;
  for (int i = 160; i >= 0; --i) {
    auto distinct = std::make_shared<Image>(*image); distinct->header.stamp.nanosec = i * 1000000U;
    descending.add(distinct, 10200000000LL);
  }
  check(descending.frames.size() == 160 && stamp(descending.frames.front()->header) == 10001000000LL);
  check(std::is_sorted(descending.frames.begin(), descending.frames.end(),
    [](const auto & a, const auto & b) {return stamp(a->header) < stamp(b->header);}));
  auto bad = *image; bad.encoding = "bgr8"; check(!valid_rgb(bad)); bad = *image; bad.data.pop_back(); check(!valid_rgb(bad));
  wrong = image->header; wrong.stamp.sec = 0; check(!valid_header(wrong)); wrong.stamp.sec = -1; check(!valid_header(wrong));
  wrong = image->header; wrong.stamp.nanosec = 1000000000U; check(!valid_header(wrong));
  Array array; array.header = image->header; vision_msgs::msg::Detection2D box; box.header = array.header;
  box.bbox.size_x = 1; box.bbox.size_y = 1; vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = "person"; hypothesis.hypothesis.score = .5; box.results.push_back(hypothesis); array.detections.push_back(box);
  check(valid_array(array)); Array empty; empty.header = array.header; check(valid_array(empty));
  array.detections[0].header.frame_id = "wrong"; check(!valid_array(array)); array.detections[0] = box;
  array.detections[0].results[0].hypothesis.score = std::numeric_limits<double>::quiet_NaN(); check(!valid_array(array));
  check(within_budget(0,0,100,1,100)); check(!within_budget(1,0,1,1,100)); check(!within_budget(0,99,2,1,100));
  check(!within_budget(0,-1,1,1,100)); check(!within_budget(0,101,1,1,100));
  const std::string id(64, 'a'); Json mission = {{"schema_version", 1}, {"source_identity", id}, {"status", "completed"}};
  check(terminal_status(mission, id) == "completed"); mission["status"] = "failed"; check(terminal_status(mission, id) == "failed");
  mission["status"] = "running"; check(terminal_status(mission, id).empty());
  bool rejected = false; try {terminal_status(mission, std::string(64, 'b'));} catch (...) {rejected = true;} check(rejected);
  check(recording_status(true, false, true, false, false, 1, true) == "partial_budget");
  check(recording_status(true, true, false, false, false, 1, true) == "partial_signal");
  check(recording_status(false, true, true, false, false, 1, false) == "partial_signal");
  check(recording_status(true, false, false, true, false, 1, true) == "recording_fault");
  check(recording_status(true, false, false, false, true, 1, true) == "partial_inputs");
  check(!within_budget(0,0,std::numeric_limits<uint64_t>::max(),1,100));
  stop_requested(SIGINT); check(interrupted == SIGINT); interrupted = 0;
  stop_requested(SIGTERM); check(interrupted == SIGTERM); interrupted = 0;
  check(SourceWarmup::valid(0) && SourceWarmup::valid(7) && SourceWarmup::valid(10));
  check(!SourceWarmup::valid(-0.001) && !SourceWarmup::valid(10.001));
  check(!SourceWarmup::valid(std::numeric_limits<double>::quiet_NaN()) &&
    !SourceWarmup::valid(std::numeric_limits<double>::infinity()));
  SourceWarmup startup; startup.observe(0);
  check(startup.first_clock == 0 && !startup.exclude(1, false));
  startup.observe(10000000000LL); startup.observe(12000000000LL);
  check(startup.first_clock == 10000000000LL && startup.cutoff == 17000000000LL);
  check(startup.exclude(16999999999LL, false));
  check(!startup.exclude(17000000000LL, false) && !startup.exclude(17000000001LL, false));
  check(startup.exclude(9900000000LL, true));
  check(startup.excluded == 2 && startup.excluded_nonempty == 1 && startup.excluded_empty == 1 &&
    startup.first_excluded == 16999999999LL && startup.last_excluded == 9900000000LL);
  SourceWarmup zero; zero.seconds = 0; zero.observe(10000000000LL);
  check(zero.cutoff == zero.first_clock && !zero.exclude(zero.cutoff, false));
  History during_warmup;
  auto cached_early = std::make_shared<Image>(*image); cached_early->header.stamp.sec = 15;
  check(during_warmup.add(cached_early, 15000000000LL) == History::Added::in_order &&
    during_warmup.find(cached_early->header) && startup.exclude(15000000000LL, false));
  auto at_cutoff = std::make_shared<Image>(*image); at_cutoff->header.stamp.sec = 17;
  check(!startup.exclude(stamp(at_cutoff->header), false) && !during_warmup.find(at_cutoff->header));
  check(during_warmup.add(at_cutoff, 17000000000LL) == History::Added::in_order &&
    during_warmup.find(at_cutoff->header) == at_cutoff);
  auto steady_missing = at_cutoff->header; steady_missing.stamp.sec = 18;
  check(!startup.exclude(stamp(steady_missing), false) && !during_warmup.find(steady_missing));
  check(recording_status(true, false, false, false, true, 1, true) == "partial_inputs");
  check(recording_status(true, false, false, false, false, 1, true) == "complete_after_matching_terminal");
  // All clock-order tests call the same queue used by Capture, before ROS init.
  auto ahead = std::make_shared<Image>(*image); ahead->header.stamp.nanosec = 100000001;
  ClockHistory defer;
  check(defer.add(ahead, 10000000000LL, 0) == History::Added::deferred);
  check(!defer.find(ahead->header) && defer.frames.empty() && defer.waiting.size() == 1);
  check(defer.waiting_bytes == ahead->data.size() && defer.accounted());
  check(defer.advance(10100000000LL, 1).empty() && !defer.find(ahead->header));
  check(defer.advance(10100000001LL, 1.1).empty() && defer.find(ahead->header) == ahead);
  check(defer.waiting.empty() && defer.waiting_bytes == 0 && defer.decisions["promoted_in_order"] == 1 && defer.accounted());
  ClockHistory timeout;
  check(timeout.add(ahead, 10000000000LL, 0) == History::Added::deferred);
  check(timeout.advance(10000000000LL, 5).empty() && timeout.waiting.size() == 1);
  auto expired = timeout.advance(10000000000LL, 5.000001);
  check(expired.size() == 1 && expired[0].reason == "rgb_future_clock_wait_expired" &&
    !timeout.find(ahead->header) && timeout.waiting.empty() && timeout.accounted());
  ClockHistory late_clock;
  late_clock.add(ahead, 10000000000LL, 0);
  check(late_clock.advance(10100000001LL, 5.000001).size() == 1 && !late_clock.find(ahead->header));
  ClockHistory stale_defer; stale_defer.add(ahead, 10000000000LL, 0);
  auto stale_release = stale_defer.advance(18100000002LL, 1);
  check(stale_release.size() == 1 && stale_release[0].reason == "rgb_future_became_stale" && stale_defer.accounted());
  ClockHistory boundary_defer; boundary_defer.add(ahead, 10000000000LL, 0);
  check(boundary_defer.advance(18100000001LL, 1).empty() && boundary_defer.find(ahead->header));
  ClockHistory duplicates; duplicates.add(ahead, 10000000000LL, 0);
  check(duplicates.add(std::make_shared<Image>(*ahead), 10000000000LL, 1) == History::Added::identical_duplicate);
  check(duplicates.deferred_received == 1 && duplicates.waiting.size() == 1 && duplicates.accounted());
  auto changed_ahead = std::make_shared<Image>(*ahead); changed_ahead->data[0] ^= 1;
  check(duplicates.add(changed_ahead, 10000000000LL, 2) == History::Added::conflict);
  check(duplicates.waiting.empty() && duplicates.waiting_bytes == 0 && duplicates.accounted() &&
    duplicates.decisions["conflicting_duplicate_removed"] == 1);
  ClockHistory wrong_frame; wrong_frame.add(ahead, 10000000000LL, 0);
  auto different_frame = ahead->header; different_frame.frame_id = "other";
  wrong_frame.advance(10100000001LL, 1);
  check(!wrong_frame.find(different_frame) && wrong_frame.find(ahead->header));
  ClockHistory cap_frames;
  for (int i = 0; i < 160; ++i) {
    auto f = std::make_shared<Image>(*ahead); f->header.stamp.nanosec += i;
    check(cap_frames.add(f, 10000000000LL, 0) == History::Added::deferred);
  }
  auto over_frame = std::make_shared<Image>(*ahead); over_frame->header.stamp.nanosec += 160;
  check(cap_frames.add(over_frame, 10000000000LL, 0) == History::Added::future_capacity);
  check(cap_frames.waiting.size() == 160 && cap_frames.high_water_frames == 160 && cap_frames.accounted());
  auto ready = std::make_shared<Image>(*image);
  check(cap_frames.add(ready, 10000000000LL, 0) == History::Added::in_order);
  check(cap_frames.frames.size() + cap_frames.waiting.size() == 160 && !cap_frames.find(ready->header));
  ClockHistory mixed;
  mixed.add(image, 10000000000LL, 0); mixed.add(ahead, 10000000000LL, 0);
  check(mixed.high_water_frames == 2 && mixed.high_water_bytes == image->data.size() + ahead->data.size());
  ClockHistory cap_bytes;
  for (int i = 0; i < 16; ++i) {
    auto f = std::make_shared<Image>(*padded); f->header.stamp.nanosec = 200000000 + i;
    check(cap_bytes.add(f, 10000000000LL, 0) == History::Added::deferred);
  }
  auto over_byte = std::make_shared<Image>(*padded); over_byte->header.stamp.nanosec = 200000016;
  check(cap_bytes.add(over_byte, 10000000000LL, 0) == History::Added::future_capacity);
  check(cap_bytes.waiting_bytes == kHistoryBytes && cap_bytes.high_water_bytes == kHistoryBytes && cap_bytes.accounted());
  ClockHistory final_pending; final_pending.add(ahead, 10000000000LL, 0);
  check(final_pending.waiting.size() == 1 && final_pending.frames.empty());
  auto final_drops = final_pending.finish_waiting();
  check(final_drops.size() == 1 && final_drops[0].reason == "rgb_future_pending_at_end" &&
    final_pending.waiting_bytes == 0 && final_pending.accounted());
  check(recording_status(true, false, false, false, !final_drops.empty(), 1, true) == "partial_inputs");
  check(recording_status(true, true, false, false, !final_drops.empty(), 1, true) == "partial_signal");
  ClockHistory bad_accounting; bad_accounting.add(ahead, 10000000000LL, 0);
  ++bad_accounting.deferred_received; check(!bad_accounting.accounted());
  ClockHistory bad_wait; check(bad_wait.add(ahead, 10000000000LL,
    std::numeric_limits<double>::quiet_NaN()) == History::Added::invalid);
  bad_wait.add(ahead, 10000000000LL, 2);
  auto reversed_wall = bad_wait.advance(10000000000LL, 1);
  check(reversed_wall.size() == 1 && reversed_wall[0].reason == "rgb_future_invalid_wait_clock");
  ClockHistory ordering;
  auto further = std::make_shared<Image>(*ahead); further->header.stamp.nanosec = 200000000;
  ordering.add(further, 10000000000LL, 0); ordering.add(ahead, 10000000000LL, 0);
  check(ordering.advance(10200000000LL, 1).empty() && ordering.frames.size() == 2 &&
    ordering.frames.front() == ahead && ordering.frames.back() == further && ordering.accounted());
  const auto reliable = qos_snapshot(rclcpp::QoS(50).reliable().durability_volatile());
  check(reliable["reliability"] == "reliable" && reliable["durability"] == "volatile" &&
    reliable["history"] == "keep_last" && reliable["depth"] == 50);
  const auto best_effort = qos_snapshot(rclcpp::SensorDataQoS());
  check(best_effort["reliability"] == "best_effort" && best_effort["depth"] == 5 &&
    best_effort["reliability_policy"] != reliable["reliability_policy"]);
  std::cout << Json({{"checks", checks}, {"passed", true}, {"ROS_initialized", false}, {"live_capture_tested", false}}).dump() << std::endl;
  return 0;
}
}  // namespace
int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    try {return self_test();} catch (const std::exception & e) {std::cerr << e.what() << '\n'; return 2;}
  }
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_requested); std::signal(SIGTERM, stop_requested); int result = 2;
  try {
    auto capture = std::make_shared<Capture>(); rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(capture);
    while (rclcpp::ok() && !interrupted && capture->tick()) {executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
    result = capture->finish(); executor.remove_node(capture);
  } catch (const std::exception & e) {std::cerr << "source_image_capture: " << e.what() << std::endl;}
  rclcpp::shutdown(); return result;
}
