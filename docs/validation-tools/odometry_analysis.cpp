// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline diagnostics only: JSON and planar geometry, no ROS or motion APIs.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "nlohmann/json.hpp"
#ifndef ODOMETRY_ANALYSIS_SOURCE_SHA
#define ODOMETRY_ANALYSIS_SOURCE_SHA "standalone-build-unrecorded"
#endif
namespace
{
using Json = nlohmann::json;
constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kBracketNs = 50000000;
constexpr int64_t kPathGapNs = 2 * kBracketNs;
using Counts = std::map<std::string, std::size_t>;
double wrap(double a) {return std::remainder(a, 2 * kPi);}
struct Pose
{
  int64_t t = 0;
  double x = 0, y = 0, z = 0, yaw = 0;
  std::array<double, 4> q{0, 0, 0, 1};
  double linear = 0, angular = 0;
  bool velocity = false;
};
struct Input
{
  std::vector<Pose> poses;
  Counts counts;
};
Json read_json(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {throw std::runtime_error("Cannot open finalized JSON: " + path);}
  Json result; in >> result; return result;
}
int64_t integer(const Json & value)
{
  if (value.is_number_unsigned()) {
    const auto number = value.get<uint64_t>();
    if (number > uint64_t(std::numeric_limits<int64_t>::max())) {
      throw std::runtime_error("Integer overflow");
    }
    return static_cast<int64_t>(number);
  }
  if (value.is_number_integer()) {return value.get<int64_t>();}
  if (value.is_string()) {
    const auto text = value.get<std::string>();
    if (text.empty() || !std::all_of(text.begin(), text.end(), [](char c) {
        return c >= '0' && c <= '9';
                                    })) {throw std::runtime_error("Invalid integer string");}
    std::size_t consumed = 0; auto number = std::stoll(text, &consumed);
    if (consumed == text.size()) {return number;}
  }
  throw std::runtime_error("Expected exact integer");
}
double number(const Json & value)
{
  if (!value.is_number()) {throw std::runtime_error("Non-numeric value");}
  double result = value.get<double>();
  if (!std::isfinite(result)) {throw std::runtime_error("Nonfinite value");}
  return result;
}
int64_t native_stamp(const Json & value)
{
  int64_t sec = integer(value.at("sec"));
  int64_t nsec = value.contains("nsec") ? integer(value.at("nsec")) : 0;
  if (sec < 0 || nsec < 0 || nsec >= 1000000000 ||
    sec > (std::numeric_limits<int64_t>::max() - nsec) / 1000000000)
  {throw std::runtime_error("Invalid native timestamp");}
  const auto result = sec * 1000000000 + nsec;
  if (result <= 0) {throw std::runtime_error("Nonpositive source timestamp");}
  return result;
}
void set_quaternion(Pose & pose, const Json & array)
{
  if (!array.is_array() || array.size() != 4) {throw std::runtime_error("Quaternion shape");}
  double norm = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    pose.q[i] = number(array[i]); norm += pose.q[i] * pose.q[i];
  }
  if (std::abs(norm - 1) > .01) {throw std::runtime_error("Nonunit quaternion");}
  for (double & value : pose.q) {
    value /= std::sqrt(norm);
  }
  const auto & q = pose.q;
  pose.yaw = std::atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
}
void set_arrays(Pose & pose, const Json & position, const Json & rotation)
{
  if (!position.is_array() || position.size() != 3) {throw std::runtime_error("Position shape");}
  pose.x = number(position[0]); pose.y = number(position[1]); pose.z = number(position[2]);
  set_quaternion(pose, rotation);
}
Pose native_pose(const Json & row)
{
  Pose pose; pose.t = native_stamp(row.at("header").at("stamp"));
  const Json * robot = nullptr;
  for (const auto & item : row.at("pose")) {
    if (item.value("name", "") != "turtlebot4") {continue;}
    if (robot) {throw std::runtime_error("Duplicate exact turtlebot4 model");}
    robot = &item;
  }
  if (!robot) {throw std::runtime_error("Exact turtlebot4 model missing");}
  const auto & p = robot->at("position"); const auto & q = robot->at("orientation");
  // Gazebo protobuf JSON omits individual components whose value is zero.
  Json position = {p.value("x", 0.0), p.value("y", 0.0), p.value("z", 0.0)};
  Json rotation = {q.value("x", 0.0), q.value("y", 0.0), q.value("z", 0.0), q.value("w", 0.0)};
  set_arrays(pose, position, rotation); return pose;
}
bool same_pose(const Pose & a, const Pose & b)
{
  double same = 0, opposite = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    same += (a.q[i] - b.q[i]) * (a.q[i] - b.q[i]);
    opposite += (a.q[i] + b.q[i]) * (a.q[i] + b.q[i]);
  }
  return std::hypot(a.x - b.x, a.y - b.y) < 1e-12 && std::abs(a.z - b.z) < 1e-12 &&
         std::abs(wrap(a.yaw - b.yaw)) < 1e-12 && std::min(same, opposite) < 1e-20 &&
         a.velocity == b.velocity && std::abs(a.linear - b.linear) < 1e-12 &&
         std::abs(a.angular - b.angular) < 1e-12;
}
bool clean_samples(const Counts & counts)
{
  for (const auto & count : counts) {
    if (count.second > 0 && (count.first.find("rejected:") == 0 ||
      count.first == "reordered_source_stamps" || count.first == "conflicting_duplicate_stamps"))
    {return false;}
  }
  return true;
}
Input canonical(std::vector<Pose> incoming, Counts counts)
{
  std::map<int64_t, Pose> sorted;
  std::set<int64_t> conflicts;
  int64_t previous = 0;
  for (const auto & pose : incoming) {
    if (previous > 0 && pose.t < previous) {++counts["reordered_source_stamps"];}
    previous = pose.t;
    if (conflicts.count(pose.t)) {++counts["samples_at_conflicting_stamp"]; continue;}
    auto inserted = sorted.emplace(pose.t, pose);
    if (!inserted.second) {
      ++counts["duplicate_source_stamps"];
      if (!same_pose(inserted.first->second, pose)) {
        ++counts["conflicting_duplicate_stamps"]; conflicts.insert(pose.t); sorted.erase(pose.t);
      }
    }
  }
  Input result; result.counts = std::move(counts);
  for (const auto & pair : sorted) {
    result.poses.push_back(pair.second);
  }
  result.counts["usable_unique_samples"] = result.poses.size(); return result;
}
Input load_native(const std::string & path)
{
  std::ifstream in(path); if (!in) {throw std::runtime_error("Cannot open native JSONL: " + path);}
  std::vector<Pose> poses; Counts counts; std::string line;
  while (std::getline(in, line)) {
    ++counts["input_lines"];
    try {
      poses.push_back(native_pose(Json::parse(line)));
    } catch (const std::exception & error) {
      ++counts[std::string("rejected:") + error.what()];
    }
  }
  return canonical(std::move(poses), std::move(counts));
}
Input load_odom(const Json & input)
{
  std::vector<Pose> poses; Counts counts;
  for (const auto & row : input.at("samples")) {
    ++counts["input_samples"];
    try {
      if (!row.value("valid", false)) {throw std::runtime_error("Collector invalid sample");}
      if (row.value("header_frame", "") != "odom" || row.value("child_frame", "") != "base_link") {
        throw std::runtime_error("Unexpected odometry frames");
      }
      Pose pose; pose.t = integer(row.at("source_ns"));
      if (pose.t <= 0) {throw std::runtime_error("Nonpositive odometry timestamp");}
      if (row.contains("raw_source_sec") && row.contains("raw_source_nanosec")) {
        if (native_stamp({{"sec", row.at("raw_source_sec")},
            {"nsec", row.at("raw_source_nanosec")}}) != pose.t)
        {
          throw std::runtime_error("Raw odometry timestamp mismatch");
        }
      }
      set_arrays(pose, row.at("position_xyz"), row.at("quaternion_xyzw"));
      const auto & v = row.at("linear_velocity_xyz");
      const auto & w = row.at("angular_velocity_xyz");
      if (v.size() != 3 || w.size() != 3) {throw std::runtime_error("Velocity shape");}
      for (const auto & value : v) {
        (void)number(value);
      }
      for (const auto & value : w) {
        (void)number(value);
      }
      pose.linear = std::hypot(number(v[0]), number(v[1])); pose.angular = number(w[2]);
      pose.velocity = true;
      poses.push_back(pose);
    } catch (const std::exception & error) {
      ++counts[std::string("rejected:") + error.what()];
    }
  }
  return canonical(std::move(poses), std::move(counts));
}
struct Interpolated
{
  Pose pose;
  int64_t lower = 0, upper = 0;
};
std::optional<Interpolated> interpolate(
  const std::vector<Pose> & timeline, int64_t time,
  Counts & counts)
{
  ++counts["requested"];
  auto upper = std::lower_bound(timeline.begin(), timeline.end(), time,
      [](const Pose & pose, int64_t stamp) {return pose.t < stamp;});
  if (upper != timeline.end() && upper->t == time) {
    ++counts["exact_source_match"]; return Interpolated{*upper, time, time};
  }
  if (upper == timeline.begin()) {++counts["missing_lower_bracket"]; return std::nullopt;}
  if (upper == timeline.end()) {++counts["missing_upper_bracket"]; return std::nullopt;}
  auto lower = upper - 1;
  if (time - lower->t > kBracketNs || upper->t - time > kBracketNs) {
    ++counts["bracket_exceeds_0_05_sec"];
    if (time - lower->t > kBracketNs) {++counts["lower_exceeds_0_05_sec"];}
    if (upper->t - time > kBracketNs) {++counts["upper_exceeds_0_05_sec"];}
    return std::nullopt;
  }
  const double f = double(time - lower->t) / double(upper->t - lower->t);
  Pose pose = *lower; pose.t = time;
  pose.x += f * (upper->x - lower->x); pose.y += f * (upper->y - lower->y);
  pose.z += f * (upper->z - lower->z);
  pose.yaw = wrap(lower->yaw + f * wrap(upper->yaw - lower->yaw));
  pose.velocity = lower->velocity && upper->velocity;
  pose.linear += f * (upper->linear - lower->linear);
  pose.angular += f * (upper->angular - lower->angular);
  ++counts["interpolated"]; return Interpolated{pose, lower->t, upper->t};
}
struct Alignment
{
  double x = 0, y = 0, yaw = 0;
  Pose apply(Pose odom) const
  {
    double ox = odom.x, oy = odom.y;
    odom.x = x + cos(yaw) * ox - sin(yaw) * oy; odom.y = y + sin(yaw) * ox + cos(yaw) * oy;
    odom.yaw = wrap(odom.yaw + yaw); return odom;
  }
};
Alignment initial_alignment(const Pose & world, const Pose & odom)
{
  double yaw = wrap(world.yaw - odom.yaw);
  return {world.x - cos(yaw) * odom.x + sin(yaw) * odom.y,
    world.y - sin(yaw) * odom.x - cos(yaw) * odom.y, yaw};
}
Json pose_json(const Pose & p) {return {{"source_ns", p.t}, {"xy_yaw", {p.x, p.y, p.yaw}}};}
Json distribution(std::vector<double> values)
{
  if (values.empty()) {return {{"count", 0}};}
  double sum = 0, squares = 0; for (double value : values) {
    sum += value; squares += value * value;
  }
  std::sort(values.begin(), values.end());
  const auto n = values.size();
  return {{"count", n}, {"minimum", values.front()}, {"median", n % 2 ? values[n / 2] :
      (values[n / 2 - 1] + values[n / 2]) / 2},
    {"p95", values[std::size_t(std::ceil(.95 * n)) - 1]},
    {"maximum", values.back()}, {"mean", sum / n}, {"rmse", std::sqrt(squares / n)}};
}
struct Errors
{
  std::vector<double> horizontal, yaw;
  void add(const Pose & estimate, const Pose & world)
  {
    horizontal.push_back(std::hypot(estimate.x - world.x, estimate.y - world.y));
    yaw.push_back(std::abs(wrap(estimate.yaw - world.yaw)));
  }
  Json json() const
  {
    return {{"horizontal_m", distribution(horizontal)},
      {"absolute_wrapped_yaw_rad", distribution(yaw)}};
  }
};
Json trajectory(const std::vector<Pose> & poses)
{
  double path = 0, turn = 0, signed_turn = 0; std::size_t gaps = 0; int64_t max_gap = 0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const auto gap = poses[i].t - poses[i - 1].t; max_gap = std::max(max_gap, gap);
    if (gap <= 0 || gap > kPathGapNs) {++gaps; continue;}
    path += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    const auto angle = wrap(poses[i].yaw - poses[i - 1].yaw); turn += std::abs(angle);
    signed_turn += angle;
  }
  Json result = {{"samples", poses.size()}, {"path_length_m", path},
    {"cumulative_absolute_turn_rad", turn},
    {"signed_unwrapped_turn_rad", signed_turn}, {"disconnected_gaps", gaps},
    {"maximum_adjacent_gap_sec", max_gap * 1e-9},
    {"maximum_connected_interval_sec", kPathGapNs * 1e-9}};
  if (!poses.empty()) {
    result["first_source_ns"] = poses.front().t; result["last_source_ns"] = poses.back().t;
    result["source_span_sec"] = (poses.back().t - poses.front().t) * 1e-9;
  }
  return result;
}
std::string motion_phase(const Pose & pose)
{
  return !pose.velocity ? "unknown" : (pose.linear > .02 ||
         std::abs(pose.angular) > .03 ? "motion" : "stationary");
}
Pose source_pose(const Json & row)
{
  Pose pose; pose.t = integer(row.at("source_ns"));
  if (pose.t <= 0) {throw std::runtime_error("Nonpositive image timestamp");}
  if (row.contains("base_transform_at_image")) {
    const auto & transform = row.at("base_transform_at_image");
    set_arrays(pose, transform.at("translation"), transform.at("rotation_xyzw"));
  } else {
    set_arrays(pose, row.at("base_translation_at_image"), row.at("base_quaternion_xyzw_at_image"));
  }
  return pose;
}
Json physical_domain(const std::vector<Pose> & native)
{
  std::vector<double> z, tilt, camera_z;
  for (const auto & p : native) {
    const auto & q = p.q; double up_z = 1 - 2 * (q[0] * q[0] + q[1] * q[1]);
    z.push_back(p.z); tilt.push_back(acos(std::clamp(up_z, -1.0, 1.0)) * 180 / kPi);
    camera_z.push_back(p.z + 2 * (q[0] * q[2] - q[1] * q[3]) * (-.0596) + up_z * .24353);
  }
  return {{"exact_native_model", "turtlebot4"}, {"root_z_m", distribution(z)},
    {"physical_up_tilt_deg", distribution(tilt)},
    {"composed_camera_height_m", distribution(camera_z)},
    {"declared_fixed_mount_xyz_m", {-.0596, 0, .24353}},
    {"scope",
      "Observed native model poses only; assumes declared rigid mount, not virtual TF or every future pose"}};
}
struct ActionWindow
{
  int64_t start = 0, end = 0;
  std::string action, terminal;
  bool complete = false;
};
std::vector<ActionWindow> action_windows(const std::string & path, Counts & counts)
{
  std::ifstream file(path); if (!file) {throw std::runtime_error("Cannot read events JSONL");}
  std::vector<ActionWindow> result; std::optional<ActionWindow> active; std::string line;
  while (std::getline(file, line)) {
    try {
      auto row = Json::parse(line); auto event = row.value("event", "");
      if (event == "action_started") {
        if (active) {
          active->terminal = "overlapping_start"; result.push_back(*active);
          ++counts["overlapping_starts"];
        }
        active = ActionWindow{integer(row.at("sim_ns")), 0, row.value("action", ""), "open", false};
      } else if (event == "action_result" || event == "action_interrupted") {
        if (!active) {++counts["terminal_without_active_start"]; continue;}
        active->end = integer(row.at("sim_ns")); active->terminal = event;
        active->complete = active->end >= active->start; result.push_back(*active); active.reset();
      }
    } catch (const std::exception &) {
      ++counts["malformed_event_lines"];
    }
  }
  if (active) {result.push_back(*active); ++counts["open_action_windows"];}
  return result;
}
int analyze(int argc, char ** argv)
{
  if (argc != 6 && argc != 7) {
    std::cerr <<
      "odometry_analysis MANIFEST ODOM.json NATIVE.jsonl SOURCE_POSES.json OUTPUT.json [EVENTS.jsonl]\n";
    return 2;
  }
  const auto manifest = read_json(argv[1]); const auto raw_odom = read_json(argv[2]);
  const auto raw_source = read_json(argv[4]); const auto odom = load_odom(raw_odom);
  const auto native = load_native(argv[3]);
  if (odom.poses.empty() || native.poses.empty()) {
    throw std::runtime_error("No usable native/odometry timeline");
  }
  std::filesystem::path output(argv[5]); if (!output.parent_path().empty()) {
    std::filesystem::create_directories(output.parent_path());
  }
  std::ofstream odom_csv(output.string() + ".odom.csv");
  odom_csv
                                                                                                                                                                           <<
    "source_ns,native_x,native_y,native_yaw,aligned_odom_x,aligned_odom_y,aligned_odom_yaw,horizontal_error_m,yaw_error_rad,phase,odom_lower_ns,odom_upper_ns\n"
                                                                                                                                                                           <<
    std::setprecision(17);
  Counts matching; std::optional<Alignment> alignment; Json alignment_record; Errors odom_errors;
  std::map<std::string, Errors> odom_phases; std::vector<Pose> matched_odom, matched_native;
  for (const auto & world : native.poses) {
    auto sample = interpolate(odom.poses, world.t, matching); if (!sample) {continue;}
    if (!alignment) {
      alignment = initial_alignment(world, sample->pose);
      alignment_record = {{"source_ns", world.t}, {"world_anchor", pose_json(world)},
        {"odom_anchor", pose_json(sample->pose)},
        {"world_from_odom_xy_yaw", {alignment->x, alignment->y, alignment->yaw}}, {"fit_count", 1},
        {"refit_after_anchor", false},
        {"method", "One earliest matched pose: yaw difference and translation; no scale fit"}};
    }
    const auto estimate = alignment->apply(sample->pose);
    const auto phase = motion_phase(sample->pose);
    odom_errors.add(estimate, world); odom_phases[phase].add(estimate, world);
    matched_odom.push_back(sample->pose); matched_native.push_back(world);
    odom_csv << world.t << ',' << world.x << ',' << world.y << ',' << world.yaw << ',' <<
      estimate.x << ',' << estimate.y << ',' << estimate.yaw << ',' <<
      std::hypot(estimate.x - world.x,
        estimate.y - world.y) << ',' << std::abs(wrap(estimate.yaw - world.yaw)) << ',' << phase <<
      ',' << sample->lower << ',' << sample->upper << '\n';
  }
  if (!alignment) {
    throw std::runtime_error("No native/odometry samples meet the two-sided 0.05s bracket limit");
  }
  std::ofstream amcl_csv(output.string() + ".amcl.csv");
  amcl_csv
                                                                                                                                                          <<
    "source_ns,native_x,native_y,native_yaw,map_x,map_y,map_yaw,horizontal_error_m,yaw_error_rad,probe_phase,native_lower_ns,native_upper_ns\n"
                                                                                                                                                          <<
    std::setprecision(17);
  Errors amcl_errors; Counts amcl_matching, source_counts;
  std::map<std::string, Errors> amcl_phases; std::set<int64_t> images;
  for (const auto & row : raw_source.at("processed_records")) {
    ++source_counts["input_records"];
    try {
      const auto map = source_pose(row);
      if (!images.insert(map.t).second) {++source_counts["duplicate_source_images"]; continue;}
      const auto world = interpolate(native.poses, map.t, amcl_matching); if (!world) {continue;}
      const auto phase = row.value("phase", "unknown");
      amcl_errors.add(map, world->pose); amcl_phases[phase].add(map, world->pose);
      ++source_counts["matched_distinct_images"];
      amcl_csv << map.t << ',' << world->pose.x << ',' << world->pose.y << ',' << world->pose.yaw <<
        ',' << map.x << ',' << map.y << ',' << map.yaw << ',' <<
        std::hypot(map.x - world->pose.x,
          map.y - world->pose.y) << ',' << std::abs(wrap(map.yaw - world->pose.yaw)) << ',' <<
        phase << ',' << world->lower << ',' << world->upper << '\n';
    } catch (const std::exception & error) {
      ++source_counts[std::string("rejected:") + error.what()];
    }
  }
  odom_csv.close(); amcl_csv.close(); if (!odom_csv || !amcl_csv) {
    throw std::runtime_error("Cannot write sample CSVs");
  }
  Json phases = Json::object(), source_phases = Json::object();
  for (const auto & phase : odom_phases) {
    phases[phase.first] = phase.second.json();
  }
  for (const auto & phase : amcl_phases) {
    source_phases[phase.first] = phase.second.json();
  }
  const auto matched_path = trajectory(matched_odom);
  const auto criteria = manifest.at("diagnostic_criteria");
  const bool excitation = number(matched_path.at("path_length_m")) >=
    number(manifest.at("minimum_measured_odom_path_m")) &&
    number(matched_path.at("cumulative_absolute_turn_rad")) >=
    number(manifest.at("minimum_cumulative_turn_rad"));
  auto meets = [](const Json & distribution, double threshold) {
      return distribution.value("count",
        0U) >= 2 && distribution.at("p95").get<double>() <= threshold;
    };
  const auto odom_stats = odom_errors.json(), amcl_stats = amcl_errors.json();
  Json comparisons = {{"odom_p95_horizontal",
    meets(odom_stats.at("horizontal_m"), number(criteria.at("odom_p95_horizontal_m")))},
    {"odom_p95_yaw",
      meets(odom_stats.at("absolute_wrapped_yaw_rad"), number(criteria.at("odom_p95_yaw_rad")))},
    {"amcl_p95_horizontal",
      meets(amcl_stats.at("horizontal_m"), number(criteria.at("amcl_p95_horizontal_m")))},
    {"amcl_p95_yaw",
      meets(amcl_stats.at("absolute_wrapped_yaw_rad"), number(criteria.at("amcl_p95_yaw_rad")))}};
  const auto identity = manifest.at("source_identity").get<std::string>();
  const bool context_matches = raw_odom.value("source_context_identity",
      "") == identity && raw_source.value("source_context_identity", "") == identity;
  const bool captures_complete = raw_odom.value("collection_completed",
      false) && raw_source.value("collection_completed", false);
  const bool quality = context_matches && captures_complete && raw_odom.value("pass", false) &&
    raw_odom.value("use_sim_time", false) && raw_source.value("use_sim_time", false) &&
    raw_odom.value("clock_rewinds", 1) == 0 && raw_source.value("clock_rewinds", 1) == 0 &&
    clean_samples(odom.counts) && clean_samples(native.counts) && clean_samples(source_counts);
  const bool full_odom_temporal_coverage = native.poses.front().t <= odom.poses.front().t &&
    native.poses.back().t >= odom.poses.back().t;
  bool all_thresholds = true; for (const auto & value : comparisons) {
    all_thresholds = all_thresholds && value.get<bool>();
  }
  Json result = {{"schema_version", 1}, {"tool", "odometry_analysis"}, {"analysis_completed", true},
    {"analysis_source_sha256", ODOMETRY_ANALYSIS_SOURCE_SHA}, {"source_context_identity", identity},
    {"interpretation",
      "Independent diagnostic only; no production truth input, parameter tuning, mission PASS or person accuracy claim"},
    {"native_model_exact_name", "turtlebot4"}, {"map_equals_native_world_assignment", true},
    {"interpolation",
      {{"maximum_each_bracket_sec", .05}, {"extrapolation_allowed", false}, {"xy", "linear"},
        {"yaw", "shortest wrapped arc"}}},
    {"percentiles",
      "p95 nearest rank ceil(0.95*n); median midpoint for even n; RMSE over absolute errors"},
    {"alignment", alignment_record},
    {"odometry_capture_metadata",
      {{"collection_completed", raw_odom.value("collection_completed", false)},
        {"pass", raw_odom.value("pass", false)},
        {"collection_wall_sec", raw_odom.value("collection_wall_sec", 0.0)},
        {"collector_source_sha256", raw_odom.value("collector_source_sha256", "")}}},
    {"source_capture_metadata",
      {{"collection_completed", raw_source.value("collection_completed", false)},
        {"pass", raw_source.value("pass", false)},
        {"a4_contract_pass", raw_source.value("a4_contract_pass", false)},
        {"b3_motion_source_contract_pass",
          raw_source.value("b3_motion_source_contract_pass", false)},
        {"collector_source_sha256", raw_source.value("collector_source_sha256", "")}}},
    {"native_input", native.counts}, {"odometry_input", odom.counts},
    {"native_to_odom_matching", matching},
    {"source_input", source_counts}, {"source_to_native_matching", amcl_matching},
    {"odometry_full_capture_trajectory", trajectory(odom.poses)},
    {"native_full_capture_trajectory", trajectory(native.poses)},
    {"matched_odometry_trajectory", matched_path},
    {"matched_native_trajectory", trajectory(matched_native)},
    {"relative_aligned_odometry_error", odom_stats},
    {"odometry_error_by_measured_speed_phase", phases},
    {"direct_map_world_error_at_processed_images", amcl_stats},
    {"map_world_error_by_probe_phase", source_phases},
    {"phase_note",
      "Probe labels use nearest odometry within 0.15s; these are detector-sampled speed phases, not supervisor mission states"},
    {"physical_render_pose_observations", physical_domain(native.poses)},
    {"predeclared_manifest", manifest},
    {"diagnostic_motion_qualification_uses_matched_cohort", true},
    {"minimum_motion_qualified", excitation},
    {"contexts_match_manifest", context_matches}, {"matched_diagnostic_inputs_qualified", quality},
    {"all_collector_contracts_pass",
      raw_odom.value("pass", false) && raw_source.value("pass", false)},
    {"native_covers_full_odometry_capture", full_odom_temporal_coverage},
    {"qualification_note",
      "Matched-cohort arithmetic/input qualification only. Original source A4/B3/overall pass flags remain separate, and neither short native overlap nor these diagnostics verifies the full 300-wall-second contract."},
    {"threshold_comparisons", comparisons},
    {"diagnostic_criteria_met", quality && excitation && all_thresholds},
    {"diagnostic_status",
      !quality ||
      !excitation ? "INCONCLUSIVE" :
      (all_thresholds ? "WITHIN_DECLARED_LIMITS" : "EXCEEDS_DECLARED_LIMITS")},
    {"diagnostic_scope",
      "Only the temporally matched cohort; no complete-capture or collector-contract PASS"},
    {"mission_pass_claimed", false}};
  Json input_metadata = Json::array();
  for (int i : {1, 2, 3, 4}) {
    input_metadata.push_back({{"path", argv[i]}, {"bytes", std::filesystem::file_size(argv[i])}});
  }
  result["input_files"] = input_metadata;
  if (argc == 7) {
    Counts event_counts; const auto windows = action_windows(argv[6], event_counts);
    Json groups = Json::array();
    for (const auto & window : windows) {
      Errors errors; std::vector<Pose> op, wp;
      if (window.complete) {
        for (std::size_t i = 0; i < matched_odom.size(); ++i) {
          if (matched_odom[i].t<window.start || matched_odom[i].t> window.end) {continue;}
          op.push_back(matched_odom[i]); wp.push_back(matched_native[i]);
          errors.add(alignment->apply(matched_odom[i]), matched_native[i]);
        }
      }
      groups.push_back({{"action", window.action}, {"start_sim_ns", window.start},
          {"end_sim_ns", window.end},
          {"terminal_event", window.terminal}, {"closed_window", window.complete},
          {"aligned_odometry_error", errors.json()},
          {"odom_trajectory", trajectory(op)}, {"native_trajectory", trajectory(wp)}});
    }
    result["action_window_parse_counts"] = event_counts; result["action_windows"] = groups;
    result["action_window_note"] =
      "Supervisor envelopes include worker discovery; interrupted windows close explicitly; open windows get no metrics. These boundaries do not prove physical stops, so no rotation calibration ratio is fitted.";
    result["input_files"].push_back({{"path", argv[6]},
        {"bytes", std::filesystem::file_size(argv[6])}});
  }
  std::ofstream out(output); out << result.dump(2) << '\n'; out.close();
  if (!out) {throw std::runtime_error("Cannot write analysis JSON");}
  std::cout << Json{{"output", output.string()},
    {"diagnostic_status", result.at("diagnostic_status")},
    {"relative_aligned_odometry_error", odom_stats},
    {"direct_map_world_error_at_processed_images", amcl_stats},
    {"minimum_motion_qualified", excitation}, {"mission_pass_claimed", false}}.dump(2) << '\n';
  return 0;
}
int self_test()
{
  std::size_t checks = 0;
  auto need = [&checks](bool value) {
      ++checks; if (!value) {
        throw std::runtime_error("Self-test #" + std::to_string(checks));
      }
    };
  auto near = [](double a, double b) {return std::abs(a - b) < 1e-10;};
  Pose odom; odom.t = 1000000000; odom.x = 2; odom.y = -1; odom.yaw = kPi - .1;
  Alignment expected{5, -3, .7}; Pose world = expected.apply(odom);
  auto fit = initial_alignment(world, odom); auto first = fit.apply(odom);
  need(near(first.x, world.x) && near(first.y, world.y) && near(wrap(first.yaw - world.yaw), 0));
  need(near(fit.x, expected.x) && near(fit.y, expected.y) && near(fit.yaw, expected.yaw));
  auto later_odom = odom; later_odom.t += 40000000; later_odom.x += 1;
  auto later_world = expected.apply(later_odom); later_odom.x += .2; later_odom.yaw += .1;
  auto drifted = fit.apply(later_odom);
  need(near(std::hypot(drifted.x - later_world.x, drifted.y - later_world.y), .2));
  need(near(std::abs(wrap(drifted.yaw - later_world.yaw)), .1)); // Refitting would incorrectly erase both errors.
  Pose a, b; a.t = 1000000000; b.t = 1080000000; a.yaw = kPi - .02; b.yaw = -kPi + .02; b.x = 2;
  Counts counts; auto middle = interpolate({a, b}, 1040000000, counts);
  need(middle && near(middle->pose.x, 1) && near(std::abs(middle->pose.yaw), kPi));
  need(!interpolate({a, b}, 999999999, counts)); need(!interpolate({a, b}, 1080000001, counts));
  b.t = 1120000000; need(!interpolate({a, b}, 1060000000, counts));
  need(interpolate({a}, a.t, counts).has_value());
  b = a; b.x = 1; auto conflict = canonical({a, b}, {});
  need(conflict.poses.empty() && conflict.counts.at("conflicting_duplicate_stamps") == 1);
  need(native_stamp({{"sec", "123456"}, {"nsec", 123}}) == 123456000000123LL);
  Json row = {{"header", {{"stamp", {{"sec", "1"}, {"nsec", 7}}}}}, {"pose", Json::array({
          {{"name", "nav2_turtlebot4"}, {"position", {{"x", 99}}}, {"orientation", {{"w", 1}}}},
          {{"name", "turtlebot4"}, {"position", {{"x", 2}}}, {"orientation", {{"w", 1}}}}})}};
  need(near(native_pose(row).x, 2));
  bool rejected = false; try {
    native_stamp({{"sec", "1.5"}});
  } catch (...) {
    rejected = true;
  }
  need(rejected);
  rejected = false; try {
    number("NaN");
  } catch (...) {
    rejected = true;
  }
  need(rejected);
  Pose tilted; set_quaternion(tilted, {sin(.1), 0, 0, cos(.1)});
  auto physical = physical_domain({tilted});
  need(near(physical.at("physical_up_tilt_deg").at("maximum"), .2 * 180 / kPi));
  auto stats = distribution({1, 2, 3, 4});
  need(near(stats.at("median"), 2.5) && near(stats.at("p95"), 4));
  Pose end = a; end.t += 40000000; end.x = 1; end.yaw = wrap(a.yaw + .5);
  auto path = trajectory({a, end});
  need(near(path.at("path_length_m"), 1) && near(path.at("cumulative_absolute_turn_rad"), .5));
  end.t = a.t + kPathGapNs + 1; path = trajectory({a, end});
  need(near(path.at("path_length_m"), 0) && path.at("disconnected_gaps") == 1);
  std::cout << Json{{"self_test_checks", checks}, {"all_checks_pass", true},
    {"not_simulator_acceptance", true}}.dump(2) << '\n'; return 0;
}
}
int main(int argc, char ** argv)
{
  try {
    if (argc == 2 && std::string(argv[1]) == "--self-test") {
      return self_test();
    }
    return analyze(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "odometry_analysis: " << error.what() << '\n'; return 2;
  }
}
