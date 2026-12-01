// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline warehouse geometry inspection: no ROS, no robot commands, no person data.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "search/coverage_plan.hpp"

namespace sc = search_coverage;
namespace
{
struct Point {double x; double y;};
struct FloorPoint {Point p; int index; bool navigable;};

std::string token(std::istream & stream)
{
  std::string value;
  while (stream >> value) {
    if (value[0] != '#') {return value;}
    std::string comment;
    std::getline(stream, comment);
  }
  throw std::runtime_error("truncated PGM header");
}

// Exact separable squared Euclidean distance transform, cell-center distances.
std::vector<double> distance_transform_1d(const std::vector<double> & f)
{
  const int n = static_cast<int>(f.size());
  std::vector<int> v(n);
  std::vector<double> z(n + 1), d(n);
  int k = 0;
  v[0] = 0;
  z[0] = -1e30;
  z[1] = 1e30;
  for (int q = 1; q < n; ++q) {
    double s;
    do {
      const int p = v[k];
      s = ((f[q] + q * q) - (f[p] + p * p)) / (2.0 * (q - p));
      if (s <= z[k]) {--k;} else {break;}
    } while (k >= 0);
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e30;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    const double delta = q - v[k];
    d[q] = delta * delta + f[v[k]];
  }
  return d;
}

class Grid
{
public:
  explicit Grid(const std::string & path)
  {
    std::ifstream stream(path, std::ios::binary);
    if (!stream || token(stream) != "P5") {throw std::runtime_error("expected P5 map");}
    width = std::stoi(token(stream));
    height = std::stoi(token(stream));
    if (std::stoi(token(stream)) != 255) {throw std::runtime_error("expected 8-bit map");}
    stream.get();
    pixels.resize(width * height);
    stream.read(reinterpret_cast<char *>(pixels.data()), pixels.size());
    if (!stream) {throw std::runtime_error("truncated map pixels");}
    clearances.resize(pixels.size());
    std::vector<double> row(width), col(height);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {row[x] = free(x, y) ? 1e12 : 0.0;}
      auto d = distance_transform_1d(row);
      for (int x = 0; x < width; ++x) {clearances[y * width + x] = d[x];}
    }
    for (int x = 0; x < width; ++x) {
      for (int y = 0; y < height; ++y) {col[y] = clearances[y * width + x];}
      auto d = distance_transform_1d(col);
      for (int y = 0; y < height; ++y) {
        // Subtract the blocked-cell half diagonal: clearance is to its area.
        const double boundary = std::min(
          {x + 0.5, width - x - 0.5,
            y + 0.5, height - y - 0.5}) * resolution;
        clearances[y * width + x] = std::max(
          0.0, std::min(
            boundary,
            std::sqrt(d[y]) * resolution - resolution / std::sqrt(2.0)));
      }
    }
  }

  int index(Point p) const
  {
    const int x = static_cast<int>(std::floor((p.x - origin_x) / resolution));
    const int y = height - 1 - static_cast<int>(std::floor((p.y - origin_y) / resolution));
    return x < 0 || x >= width || y < 0 || y >= height ? -1 : y * width + x;
  }
  Point point(int i) const
  {
    return {origin_x + (i % width + 0.5) * resolution,
      origin_y + (height - i / width - 0.5) * resolution};
  }
  bool free(int x, int y) const
  {
    // map_server trinary free_thresh=0.1, occupied_thresh=0.65, negate=0.
    return x >= 0 && y >= 0 && x < width && y < height && pixels[y * width + x] > 229;
  }
  bool safe(int i, double clearance) const
  {
    return i >= 0 && i < width * height && clearances[i] >= clearance;
  }
  double point_clearance(Point p) const
  {
    const int i = index(p);
    if (i < 0) {return 0.0;}
    const Point center = point(i);
    return std::max(0.0, clearances[i] - std::hypot(p.x - center.x, p.y - center.y));
  }
  double exact_point_clearance(Point p) const
  {
    // Diagnostic distance to blocked cell rectangles, not the conservative
    // center-distance-minus-half-diagonal filter used to choose robot goals.
    const int i = index(p);
    if (i < 0) {return 0.0;}
    double result = std::min({p.x - origin_x, origin_x + width * resolution - p.x,
          p.y - origin_y, origin_y + height * resolution - p.y});
    // The conservative filter differs from the nearest blocked-cell area by
    // less than four cells, including the point's cell-center displacement.
    const int radius = static_cast<int>(std::ceil(point_clearance(p) / resolution)) + 5;
    const int cx = i % width, cy = i / width;
    for (int y = std::max(0, cy - radius); y <= std::min(height - 1, cy + radius); ++y) {
      for (int x = std::max(0, cx - radius); x <= std::min(width - 1, cx + radius); ++x) {
        if (free(x, y)) {continue;}
        const Point blocked = point(y * width + x);
        const double dx = std::max(0.0, std::abs(p.x - blocked.x) - resolution / 2);
        const double dy = std::max(0.0, std::abs(p.y - blocked.y) - resolution / 2);
        result = std::min(result, std::hypot(dx, dy));
      }
    }
    return std::max(0.0, result);
  }
  std::vector<uint8_t> connected(Point start, double clearance) const
  {
    std::vector<uint8_t> visited(pixels.size());
    const int first = index(start);
    if (!safe(first, clearance)) {throw std::runtime_error("seed lacks clearance");}
    std::queue<int> queue;
    visited[first] = 1;
    queue.push(first);
    while (!queue.empty()) {
      const int i = queue.front();
      queue.pop();
      const int x = i % width, y = i / width;
      for (const auto & delta : std::array<std::pair<int, int>, 4>{
          {{1, 0}, {-1, 0}, {0, 1}, {0, -1}}})
      {
        const int nx = x + delta.first, ny = y + delta.second;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) {continue;}
        const int next = ny * width + nx;
        if (!visited[next] && safe(next, clearance)) {
          visited[next] = 1;
          queue.push(next);
        }
      }
    }
    return visited;
  }

  bool visible(Point a, Point b, double range) const
  {
    const double dx = b.x - a.x, dy = b.y - a.y;
    if (std::hypot(dx, dy) > range) {return false;}
    // Supercover grid traversal: touching an unknown/occupied cell blocks sight.
    const int ai = index(a), bi = index(b);
    if (ai < 0 || bi < 0) {return false;}
    int x = ai % width, y = ai / width;
    const int bx = bi % width, by = bi / width;
    if (!free(x, y)) {return false;}
    const double gx = (a.x - origin_x) / resolution;
    const double gy = height - (a.y - origin_y) / resolution;
    const double vx = dx / resolution, vy = -dy / resolution;
    const auto on_boundary = [](double value) {
        return std::abs(value - std::round(value)) < 1e-9;
      };
    const auto endpoint_free = [this, &on_boundary](Point p) {
        const double px = (p.x - origin_x) / resolution;
        const double py = height - (p.y - origin_y) / resolution;
        const int xmin = on_boundary(px) ? static_cast<int>(std::round(px)) - 1 :
          static_cast<int>(std::floor(px));
        const int xmax = on_boundary(px) ? xmin + 1 : xmin;
        const int ymin = on_boundary(py) ? static_cast<int>(std::round(py)) - 1 :
          static_cast<int>(std::floor(py));
        const int ymax = on_boundary(py) ? ymin + 1 : ymin;
        return free(xmin, ymin) && free(xmin, ymax) && free(xmax, ymin) && free(xmax, ymax);
      };
    if (!endpoint_free(a) || !endpoint_free(b)) {return false;}
    const auto cell_free = [this, gx, gy, vx, vy, &on_boundary](int cx, int cy) {
        if (!free(cx, cy)) {return false;}
        if (vx == 0 && on_boundary(gx)) {
          const int boundary = static_cast<int>(std::round(gx));
          if (!free(boundary - 1, cy) || !free(boundary, cy)) {return false;}
        }
        if (vy == 0 && on_boundary(gy)) {
          const int boundary = static_cast<int>(std::round(gy));
          if (!free(cx, boundary - 1) || !free(cx, boundary)) {return false;}
        }
        return true;
      };
    const int sx = vx > 0 ? 1 : -1, sy = vy > 0 ? 1 : -1;
    const double tx_delta = vx == 0 ? 1e30 : 1.0 / std::abs(vx);
    const double ty_delta = vy == 0 ? 1e30 : 1.0 / std::abs(vy);
    double tx = vx == 0 ? 1e30 : ((sx > 0 ? x + 1 - gx : gx - x) / std::abs(vx));
    double ty = vy == 0 ? 1e30 : ((sy > 0 ? y + 1 - gy : gy - y) / std::abs(vy));
    while (x != bx || y != by) {
      if (std::abs(tx - ty) < 1e-10) {
        if (!cell_free(x + sx, y) || !cell_free(x, y + sy)) {return false;}
        x += sx;
        y += sy;
        tx += tx_delta;
        ty += ty_delta;
      } else if (tx < ty) {x += sx; tx += tx_delta;} else {y += sy; ty += ty_delta;}
      if (!cell_free(x, y)) {return false;}
    }
    return true;
  }

  int width = 0, height = 0;
  double resolution = 0.03, origin_x = -15.1, origin_y = -25.0;
  std::vector<uint8_t> pixels;
  std::vector<double> clearances;
};

double dist(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}

bool single_view_visible(
  const Grid & grid, Point stop, double heading, Point target, double range,
  double minimum_range = sc::kMinimumUsableRangeM,
  double minimum_optical_depth = sc::kMinimumUsableOpticalDepthM)
{
  if (dist(stop, target) > range + 0.06) {return false;}
  const Point camera{stop.x - 0.0596 * std::cos(heading),
    stop.y - 0.0596 * std::sin(heading)};
  const double bearing = std::atan2(target.y - camera.y, target.x - camera.x);
  const double optical_depth = (target.x - camera.x) * std::cos(heading) +
    (target.y - camera.y) * std::sin(heading);
  return dist(camera, target) >= minimum_range && optical_depth >= 0.3 &&
         optical_depth >= minimum_optical_depth && sc::in_view(bearing, heading) &&
         grid.visible(camera, target, range);
}

bool view_visible(
  const Grid & grid, Point stop, double yaw, Point target, double range,
  double minimum_range = sc::kMinimumUsableRangeM,
  double minimum_optical_depth = sc::kMinimumUsableOpticalDepthM)
{
  if (dist(stop, target) > range + 0.06) {return false;}
  for (double offset : sc::kScanOffsetsRad) {
    if (single_view_visible(grid, stop, yaw + offset, target, range,
      minimum_range, minimum_optical_depth)) {return true;}
  }
  return false;
}

using Json = nlohmann::json;

struct ExecutedImage
{
  int64_t source_ns;
  double x, y, yaw, linear_speed, angular_speed, clearance;
  int waypoint, heading;
};

struct ExecutedView
{
  int waypoint = -1, heading = -1;
  bool accepted = false;
  std::string reason;
  std::size_t declared_images = 0, distinct_images = 0;
  double max_xy_error = 0, max_yaw_error = 0;
  double min_clearance = std::numeric_limits<double>::infinity();
  std::vector<ExecutedImage> images;
};

struct ExecutionEvidence
{
  std::string mode, status;
  std::size_t requested_waypoints = 0, requested_views = 0;
  std::size_t achieved_waypoints = 0, achieved_views = 0, recorded_waypoints = 0;
  bool full_route_requested = false;
  std::vector<std::string> metadata_errors;
  std::vector<ExecutedView> views;
  std::vector<ExecutedImage> images;
};

int64_t json_integer(const Json & value)
{
  if (!value.is_number_integer()) {throw std::runtime_error("expected integer");}
  if (value.is_number_unsigned() &&
    value.get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
  {
    throw std::runtime_error("integer overflow");
  }
  return value.get<int64_t>();
}

double json_finite(const Json & value)
{
  if (!value.is_number()) {throw std::runtime_error("expected finite number");}
  const double result = value.get<double>();
  if (!std::isfinite(result)) {throw std::runtime_error("expected finite number");}
  return result;
}

ExecutionEvidence executed_evidence(const Json & mission, const Grid & grid)
{
  ExecutionEvidence result;
  result.mode = mission.at("mode").get<std::string>();
  result.status = mission.at("status").get<std::string>();
  const int64_t requested = json_integer(mission.at("waypoints_required"));
  if (requested <= 0 || requested > 100000) {
    throw std::runtime_error("invalid waypoints_required");
  }
  result.requested_waypoints = static_cast<std::size_t>(requested);
  result.requested_views = result.requested_waypoints * sc::kScanOffsetsRad.size();
  if (json_integer(mission.at("views_required")) !=
    static_cast<int64_t>(result.requested_views))
  {
    result.metadata_errors.push_back("views_required_does_not_equal_waypoints_times_eight");
  }
  result.full_route_requested = result.mode == "full" &&
    result.requested_waypoints == sc::warehouse_waypoints().size() &&
    result.metadata_errors.empty();
  if (result.mode == "full" && !result.full_route_requested) {
    result.metadata_errors.push_back("full_mode_route_count_differs_from_current_plan");
  }
  const auto & records = mission.at("views");
  if (!records.is_array()) {throw std::runtime_error("views must be an array");}
  if (!mission.contains("views_completed") ||
    json_integer(mission.at("views_completed")) != static_cast<int64_t>(records.size()))
  {
    result.metadata_errors.push_back("reported_completed_views_differs_from_record_count");
  }
  std::map<std::pair<int64_t, int64_t>, std::size_t> key_counts;
  std::map<int64_t, std::size_t> stamp_counts;
  for (const auto & record : records) {
    try {
      ++key_counts[{json_integer(record.at("waypoint")),
          json_integer(record.at("heading"))}];
      std::set<int64_t> stamps;
      for (const auto & stamp : record.at("source_stamps")) {
        stamps.insert(json_integer(stamp));
      }
      for (int64_t stamp : stamps) {
        ++stamp_counts[stamp];
      }
    } catch (const std::exception &) {
      // The record itself receives an explicit schema rejection below.
    }
  }
  std::map<int, std::set<int>> completed_headings;
  for (const auto & record : records) {
    ExecutedView view;
    try {
      const int64_t waypoint = json_integer(record.at("waypoint"));
      const int64_t heading = json_integer(record.at("heading"));
      if (waypoint < 1 || waypoint > requested || heading < 0 || heading >= 8) {
        throw std::runtime_error("view_index_out_of_requested_route");
      }
      view.waypoint = static_cast<int>(waypoint);
      view.heading = static_cast<int>(heading);
      if (key_counts[{waypoint, heading}] != 1) {
        throw std::runtime_error("duplicate_waypoint_heading_record");
      }
      const auto & target = record.at("target");
      const Point goal{json_finite(target.at("x")), json_finite(target.at("y"))};
      const double yaw = json_finite(target.at("yaw"));
      const double tolerance = json_finite(target.at("position_tolerance_m"));
      if (tolerance <= 0 || tolerance > 0.25 + 1e-12) {
        throw std::runtime_error("invalid_position_tolerance");
      }
      if (result.mode == "full") {
        if (waypoint > static_cast<int64_t>(sc::warehouse_waypoints().size())) {
          throw std::runtime_error("view_not_in_current_full_route");
        }
        const auto & planned = sc::warehouse_waypoints()[waypoint - 1];
        const double intended = planned.yaw + sc::kScanOffsetsRad[heading];
        if (dist(goal, {planned.x, planned.y}) > 1e-9 ||
          std::abs(sc::wrap_angle(yaw - intended)) > 1e-9 ||
          tolerance > planned.position_tolerance_m + 1e-12)
        {
          throw std::runtime_error("target_differs_from_current_full_route");
        }
      }
      const int64_t stationary = json_integer(record.at("stationary_since_ns"));
      const int64_t settled = json_integer(record.at("settled_after_ns"));
      const int64_t completed = json_integer(record.at("completed_ns"));
      if (stationary <= 0 || settled < stationary ||
        settled - stationary < static_cast<int64_t>(sc::kHeadingSettleSimSec * 1e9))
      {
        throw std::runtime_error("insufficient_stationary_settle");
      }
      if (completed < settled ||
        completed - settled < static_cast<int64_t>(sc::kMinimumViewDwellSimSec * 1e9))
      {
        throw std::runtime_error("insufficient_stationary_dwell");
      }
      if (!record.contains("stationary_through_ns")) {
        throw std::runtime_error("stationary_through_ns_missing");
      }
      const int64_t through = json_integer(record.at("stationary_through_ns"));
      if (through < settled || through > completed ||
        through - settled < static_cast<int64_t>(sc::kMinimumViewDwellSimSec * 1e9))
      {
        throw std::runtime_error("stationary_through_ns_outside_dwell_interval");
      }
      const auto & source_stamps = record.at("source_stamps");
      if (!source_stamps.is_array()) {throw std::runtime_error("source_stamps_not_array");}
      view.declared_images = source_stamps.size();
      std::set<int64_t> sources;
      for (const auto & stamp : source_stamps) {
        const int64_t ns = json_integer(stamp);
        if (!sources.insert(ns).second) {throw std::runtime_error("duplicate_source_stamp");}
        if (ns <= settled || ns > completed) {
          throw std::runtime_error("source_stamp_outside_settled_view");
        }
        if (stamp_counts[ns] != 1) {throw std::runtime_error("source_reused_across_views");}
      }
      view.distinct_images = sources.size();
      if (sources.size() < sc::kRequiredImagesPerHeading) {
        throw std::runtime_error("insufficient_distinct_source_images");
      }
      const auto & poses = record.at("image_poses");
      if (!poses.is_array()) {throw std::runtime_error("image_poses_not_array");}
      std::map<int64_t, Json> matching;
      for (const auto & pose : poses) {
        const int64_t stamp = json_integer(pose.at("source_ns"));
        if (!sources.count(stamp)) {continue;}
        if (!matching.emplace(stamp, pose).second) {
          throw std::runtime_error("duplicate_source_pose");
        }
      }
      for (int64_t ns : sources) {
        if (!matching.count(ns)) {throw std::runtime_error("source_image_pose_missing");}
        const auto & pose = matching.at(ns);
        ExecutedImage image{ns, json_finite(pose.at("x")), json_finite(pose.at("y")),
          json_finite(pose.at("yaw")), json_finite(pose.at("linear_speed")),
          json_finite(pose.at("angular_speed")), 0.0, view.waypoint, view.heading};
        if (std::abs(image.linear_speed) > 0.02 || std::abs(image.angular_speed) > 0.03) {
          throw std::runtime_error("source_image_robot_not_stationary");
        }
        const double xy_error = dist(goal, {image.x, image.y});
        const double yaw_error = std::abs(sc::wrap_angle(image.yaw - yaw));
        if (xy_error > tolerance + 1e-12 || yaw_error > sc::kMaximumHeadingErrorRad + 1e-12) {
          throw std::runtime_error("source_image_outside_pose_gate");
        }
        const int i = grid.index({image.x, image.y});
        if (i < 0 || !grid.free(i % grid.width, i / grid.width)) {
          throw std::runtime_error("source_image_base_outside_known_free_map");
        }
        image.clearance = grid.point_clearance({image.x, image.y});
        view.max_xy_error = std::max(view.max_xy_error, xy_error);
        view.max_yaw_error = std::max(view.max_yaw_error, yaw_error);
        view.min_clearance = std::min(view.min_clearance, image.clearance);
        view.images.push_back(image);
      }
      view.accepted = true;
      view.reason = "accepted_image_time_scan_evidence";
      completed_headings[view.waypoint].insert(view.heading);
      ++result.achieved_views;
      result.images.insert(result.images.end(), view.images.begin(), view.images.end());
    } catch (const std::exception & error) {
      view.reason = error.what();
      view.images.clear();
    }
    result.views.push_back(std::move(view));
  }
  result.recorded_waypoints = completed_headings.size();
  for (const auto & entry : completed_headings) {
    if (entry.second.size() == sc::kScanOffsetsRad.size()) {++result.achieved_waypoints;}
  }
  return result;
}

std::string sha256(const std::string & bytes)
{
  constexpr std::array<uint32_t, 64> constants = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
    0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
  std::array<uint32_t, 8> hash = {
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  std::vector<uint8_t> data(bytes.begin(), bytes.end());
  const uint64_t bits = static_cast<uint64_t>(data.size()) * 8;
  data.push_back(0x80);
  while (data.size() % 64 != 56) {data.push_back(0);}
  for (int shift = 56; shift >= 0; shift -= 8) {
    data.push_back((bits >> shift) & 0xff);
  }
  const auto rotate = [](uint32_t x, unsigned n) {return (x >> n) | (x << (32 - n));};
  for (std::size_t offset = 0; offset < data.size(); offset += 64) {
    std::array<uint32_t, 64> words{};
    for (std::size_t i = 0; i < 16; ++i) {
      for (std::size_t j = 0; j < 4; ++j) {
        words[i] = (words[i] << 8) | data[offset + 4 * i + j];
      }
    }
    for (std::size_t i = 16; i < 64; ++i) {
      const uint32_t s0 = rotate(words[i - 15], 7) ^ rotate(words[i - 15], 18) ^
        (words[i - 15] >> 3);
      const uint32_t s1 = rotate(words[i - 2], 17) ^ rotate(words[i - 2], 19) ^
        (words[i - 2] >> 10);
      words[i] = words[i - 16] + s0 + words[i - 7] + s1;
    }
    auto state = hash;
    for (std::size_t i = 0; i < 64; ++i) {
      const uint32_t s1 = rotate(state[4], 6) ^ rotate(state[4], 11) ^ rotate(state[4], 25);
      const uint32_t choose = (state[4] & state[5]) ^ (~state[4] & state[6]);
      const uint32_t t1 = state[7] + s1 + choose + constants[i] + words[i];
      const uint32_t s0 = rotate(state[0], 2) ^ rotate(state[0], 13) ^ rotate(state[0], 22);
      const uint32_t majority = (state[0] & state[1]) ^ (state[0] & state[2]) ^
        (state[1] & state[2]);
      for (int j = 7; j > 0; --j) {
        state[j] = state[j - 1];
      }
      state[4] += t1;
      state[0] = t1 + s0 + majority;
    }
    for (std::size_t i = 0; i < hash.size(); ++i) {
      hash[i] += state[i];
    }
  }
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (uint32_t value : hash) {
    out << std::setw(8) << value;
  }
  return out.str();
}

std::vector<std::vector<double>> path_distances(
  const Grid & grid, const std::vector<uint8_t> & component, const std::vector<Point> & points)
{
  std::vector<std::vector<double>> lengths(points.size(), std::vector<double>(points.size()));
  for (std::size_t p = 0; p < points.size(); ++p) {
    std::vector<int> steps(grid.pixels.size(), -1);
    std::vector<int> queue;
    queue.reserve(grid.pixels.size());
    const int first = grid.index(points[p]);
    queue.push_back(first);
    steps[first] = 0;
    for (std::size_t q = 0; q < queue.size(); ++q) {
      const int i = queue[q], x = i % grid.width, y = i / grid.width;
      for (const auto & delta : std::array<std::pair<int, int>, 4>{
          {{1, 0}, {-1, 0}, {0, 1}, {0, -1}}})
      {
        const int nx = x + delta.first, ny = y + delta.second;
        if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height) {continue;}
        const int next = ny * grid.width + nx;
        if (component[next] && steps[next] < 0) {
          steps[next] = steps[i] + 1;
          queue.push_back(next);
        }
      }
    }
    for (std::size_t r = 0; r < points.size(); ++r) {
      lengths[p][r] = steps[grid.index(points[r])] * grid.resolution;
    }
  }
  return lengths;
}

[[maybe_unused]] std::vector<Point> generate(
  const Grid & grid, const std::vector<uint8_t> & component,
  const std::vector<FloorPoint> & floor, double range)
{
  std::vector<Point> candidates;
  for (double y = -23.5; y <= 24; y += 1.0) {
    for (double x = -13.5; x <= 14; x += 1.0) {
      const int i = grid.index({x, y});
      if (i >= 0 && component[i] && grid.point_clearance({x, y}) >= 0.70) {
        candidates.push_back({x, y});
      }
    }
  }
  std::vector<std::vector<int>> views(candidates.size());
  for (std::size_t c = 0; c < candidates.size(); ++c) {
    for (std::size_t f = 0; f < floor.size(); ++f) {
      if (view_visible(grid, candidates[c], 0.0, floor[f].p, range)) {
        views[c].push_back(static_cast<int>(f));
      }
    }
  }
  std::vector<bool> covered(floor.size());
  std::vector<Point> route;
  std::size_t count = 0;
  while (count < floor.size() * 0.995 && route.size() < 160) {
    std::size_t best = 0, gain = 0;
    for (std::size_t c = 0; c < candidates.size(); ++c) {
      const std::size_t unseen = std::count_if(
        views[c].begin(), views[c].end(),
        [&covered](int f) {return !covered[f];});
      if (unseen > gain) {gain = unseen; best = c;}
    }
    if (gain < 4) {break;}
    route.push_back(candidates[best]);
    for (int f : views[best]) {
      covered[f] = true;
    }
    count += gain;
  }
  // Order by shortest four-connected paths through the cleared map, so shelves
  // affect both candidate visibility and travel order.
  route.push_back({2.12, -21.3});
  const auto lengths = path_distances(grid, component, route);
  const std::size_t home = route.size() - 1;
  std::vector<std::size_t> remaining, order;
  for (std::size_t i = 0; i < home; ++i) {
    remaining.push_back(i);
  }
  std::size_t previous = home;
  while (!remaining.empty()) {
    auto closest = std::min_element(
      remaining.begin(), remaining.end(),
      [&lengths, previous](std::size_t a, std::size_t b) {
        return lengths[previous][a] < lengths[previous][b];
      });
    previous = *closest;
    order.push_back(previous);
    remaining.erase(closest);
  }
  for (int pass = 0; pass < 20; ++pass) {
    bool improved = false;
    for (std::size_t i = 0; i + 1 < order.size(); ++i) {
      for (std::size_t j = i + 1; j < order.size(); ++j) {
        const std::size_t before = i == 0 ? home : order[i - 1];
        const std::size_t after = j + 1 == order.size() ? home : order[j + 1];
        if (lengths[before][order[j]] + lengths[order[i]][after] + 0.01 <
          lengths[before][order[i]] + lengths[order[j]][after])
        {
          std::reverse(order.begin() + i, order.begin() + j + 1);
          improved = true;
        }
      }
    }
    if (!improved) {break;}
  }
  std::vector<Point> ordered;
  for (auto i : order) {
    ordered.push_back(route[i]);
  }
  return ordered;
}

// Finite, numerical feasibility audit for the unresolved target samples. The
// camera still uses the measured offset and FOV: a clear base-to-target segment
// alone does not earn visibility. This tests candidate grid centers, not every
// continuous pose, and therefore cannot prove that an edge gap is unavoidable.
[[maybe_unused]] void audit_gaps(
  const std::string & path, const Grid & grid, const std::vector<uint8_t> & component,
  const std::vector<FloorPoint> & floor, const std::vector<bool> & covered,
  double range, int candidate_step, int phases, bool probe_witnesses = false,
  double minimum_target_clearance = 0.0)
{
  if (candidate_step < 1 || candidate_step > 50 || phases < 1 || phases > 16) {
    throw std::runtime_error("invalid candidate stride or phase count");
  }
  struct Audit
  {
    FloorPoint target;
    std::size_t visible = 0;
    std::size_t without_near = 0;
    Point witness{0, 0};
    double witness_yaw = 0;
    double visible_distance_upper_bound = 0;
    std::size_t nominal_phase_configurations = 0;
    std::size_t passing_all_probes = 0;
    int best_probe_count = 0;
  };
  std::vector<Audit> audits;
  for (std::size_t f = 0; f < floor.size(); ++f) {
    if (!covered[f] && (minimum_target_clearance <= 0.0 ||
      grid.exact_point_clearance(floor[f].p) >= minimum_target_clearance))
    {
      audits.push_back({floor[f]});
    }
  }
  std::size_t candidates = 0;
  for (int y = candidate_step / 2; y < grid.height; y += candidate_step) {
    for (int x = candidate_step / 2; x < grid.width; x += candidate_step) {
      const int i = y * grid.width + x;
      if (!component[i]) {continue;}
      const Point p = grid.point(i);
      ++candidates;
      for (auto & audit : audits) {
        const double distance = dist(p, audit.target.p);
        if (distance > range + 0.0596) {continue;}
        bool visible = false, without_near = false;
        for (int phase = 0; phase < phases; ++phase) {
          const double yaw = phase * sc::kPi / (4 * phases);
          if (view_visible(grid, p, yaw, audit.target.p, range)) {
            if (!audit.visible) {audit.witness = p; audit.witness_yaw = yaw;}
            visible = without_near = true;
            break;
          }
          without_near = without_near ||
            view_visible(grid, p, yaw, audit.target.p, range, 0.0, 0.0);
        }
        if (visible) {++audit.visible;}
        if (without_near) {
          ++audit.without_near;
          // An upper bound, not a measured camera distance: the camera offset
          // is 0.0596 m, regardless of which heading supplied line of sight.
          audit.visible_distance_upper_bound = std::max(
            audit.visible_distance_upper_bound, distance + 0.0596);
        }
      }
    }
  }
  if (probe_witnesses) {
    for (auto & audit : audits) {
      if (!audit.visible) {continue;}
      for (int y = candidate_step / 2; y < grid.height; y += candidate_step) {
        for (int x = candidate_step / 2; x < grid.width; x += candidate_step) {
          const int i = y * grid.width + x;
          if (!component[i]) {continue;}
          const Point p = grid.point(i);
          if (dist(p, audit.target.p) > range + 0.0596) {continue;}
          for (int phase = 0; phase < phases; ++phase) {
            const double yaw = phase * sc::kPi / (4 * phases);
            if (!view_visible(grid, p, yaw, audit.target.p, range)) {continue;}
            ++audit.nominal_phase_configurations;
            int passed = 0;
            for (int position = 0; position < 9; ++position) {
              Point displaced = p;
              if (position) {
                const double angle = (position - 1) * sc::kPi / 4;
                displaced.x += 0.05 * std::cos(angle);
                displaced.y += 0.05 * std::sin(angle);
              }
              for (double error : {-sc::kMaximumHeadingErrorRad, 0.0,
                  sc::kMaximumHeadingErrorRad})
              {
                passed += view_visible(grid, displaced, yaw + error, audit.target.p, range);
              }
            }
            audit.best_probe_count = std::max(audit.best_probe_count, passed);
            if (passed == 27) {++audit.passing_all_probes;}
          }
        }
      }
    }
  }
  std::ofstream out(path);
  if (!out) {throw std::runtime_error("cannot write candidate audit CSV");}
  out << "target_x_m,target_y_m,reachable_safe,candidate_spacing_m,heading_phases,"
    "connected_candidate_positions,visible_candidate_positions,"
    "visible_positions_ignoring_near_cutoff,"
    "largest_visible_camera_distance_upper_bound_m,"
    "witness_x_m,witness_y_m,witness_first_yaw_rad,nominal_phase_configurations,"
    "passing_all_27_probes,largest_passing_probe_count,total_probes\n" << std::setprecision(12);
  std::size_t witnessed = 0, near_limited = 0;
  for (const auto & audit : audits) {
    out << audit.target.p.x << ',' << audit.target.p.y << ',' << audit.target.navigable << ','
        << candidate_step * grid.resolution << ',' << phases << ',' << candidates << ','
        << audit.visible << ',' << audit.without_near << ','
        << audit.visible_distance_upper_bound << ',';
    if (audit.visible) {
      ++witnessed;
      out << audit.witness.x << ',' << audit.witness.y << ',' << audit.witness_yaw;
    } else {out << ",,";}
    if (!audit.visible && audit.without_near) {++near_limited;}
    out << ',' << audit.nominal_phase_configurations << ',' << audit.passing_all_probes << ','
        << audit.best_probe_count << ',' << (probe_witnesses ? 27 : 0) << '\n';
  }
  std::cout << "candidate_audit_spacing=" << candidate_step * grid.resolution
            << " phases=" << phases << " positions=" << candidates
            << " target_gaps=" << audits.size() << " witnessed=" << witnessed
            << " without_near_cutoff_only=" << near_limited << '\n';
}

[[maybe_unused]] void pose_sensitivity(
  const std::string & path, const Grid & grid, const std::vector<FloorPoint> & floor,
  double range)
{
  std::ofstream out(path);
  if (!out) {throw std::runtime_error("cannot write pose sensitivity CSV");}
  out << "position_probe,world_offset_direction_rad,yaw_offset_rad,"
    "poses_below_planning_clearance,visible_all_free,total_all_free,"
    "visible_reachable_safe,total_reachable_safe\n" << std::setprecision(12);
  for (int position = 0; position < 9; ++position) {
    for (double error : {-sc::kMaximumHeadingErrorRad, 0.0, sc::kMaximumHeadingErrorRad}) {
      std::vector<bool> covered(floor.size());
      std::size_t invalid = 0, seen = 0, safe = 0, safe_seen = 0;
      const double angle = position ? (position - 1) * sc::kPi / 4 : 0.0;
      for (const auto & w : sc::warehouse_waypoints()) {
        Point displaced{w.x, w.y};
        if (position) {
          displaced.x += w.position_tolerance_m * std::cos(angle);
          displaced.y += w.position_tolerance_m * std::sin(angle);
        }
        if (grid.point_clearance(displaced) < sc::kPlanningClearanceM) {++invalid;}
        for (std::size_t f = 0; f < floor.size(); ++f) {
          if (!covered[f] && view_visible(grid, displaced, w.yaw + error, floor[f].p, range)) {
            covered[f] = true;
          }
        }
      }
      for (std::size_t f = 0; f < floor.size(); ++f) {
        seen += covered[f];
        safe += floor[f].navigable;
        safe_seen += covered[f] && floor[f].navigable;
      }
      out << position << ',' << angle << ',' << error << ',' << invalid << ',' << seen << ','
          << floor.size() << ',' << safe_seen << ',' << safe << '\n';
    }
  }
}

[[maybe_unused]] void svg(
  const std::string & path, const Grid & grid, const std::vector<Point> & route,
  const std::vector<FloorPoint> & floor, const std::vector<bool> & covered, double range,
  int sample_step, const std::vector<double> & headings,
  const std::vector<double> & position_tolerances, bool executed = false)
{
  std::ofstream out(path);
  const double scale = 22.0;
  const auto sx = [scale](double x) {return 50 + (x + 15.1) * scale;};
  const auto sy = [scale](double y) {return 65 + (25.22 - y) * scale;};
  const auto visible_samples = std::count(covered.begin(), covered.end(), true);
  const auto gap_samples = floor.size() - visible_samples;
  out <<
    "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1040\" height=\"1230\" "
    "viewBox=\"0 0 1040 1230\">\n"
      <<
    "<defs><marker id=\"arrow\" markerWidth=\"6\" markerHeight=\"6\" refX=\"5\" "
    "refY=\"3\" orient=\"auto\"><path d=\"M0,0 L6,3 L0,6\" "
    "fill=\"#34669a\"/></marker></defs>\n"
      << "<rect width=\"1040\" height=\"1230\" fill=\"white\"/>"
      <<
    "<g font-family=\"sans-serif\" fill=\"#152c40\"><text x=\"48\" y=\"26\" font-size=\"21\">"
      << (executed ? "Recorded image-time visibility · " : "Warehouse coverage plan · map frame · ")
      << route.size() << (executed ? " source images</text>" : " stops</text>")
      << "<text x=\"48\" y=\"47\" font-size=\"13\">"
      << (executed ? "Recorded single camera sectors; radial " : "Static geometry; radial ") <<
    sc::kMinimumUsableRangeM << "–" << range <<
    " m, axial ≥" << sc::kMinimumUsableOpticalDepthM <<
    (executed ? " m; valid image-time scan evidence only</text></g>\n" :
  " m; 0.45 m goal clearance; exact planned poses</text></g>\n");
  out << "<defs><clipPath id=\"map-clip\"><rect x=\"50\" y=\"65\" width=\"" <<
    grid.width * grid.resolution * scale << "\" height=\"" <<
    grid.height * grid.resolution * scale <<
    "\"/></clipPath></defs><g clip-path=\"url(#map-clip)\" shape-rendering=\"crispEdges\">";
  for (std::size_t f = 0; f < floor.size(); ) {
    std::size_t end = f + 1;
    while (end < floor.size() && covered[end] == covered[f] &&
      floor[end].navigable == floor[f].navigable &&
      floor[end].index / grid.width == floor[f].index / grid.width &&
      floor[end].index == floor[end - 1].index + sample_step) {++end;}
    const double side = sample_step * grid.resolution * scale;
    out << "<rect x=\"" << sx(floor[f].p.x) - side / 2 << "\" y=\"" << sy(floor[f].p.y) - side / 2
        << "\" width=\"" << side * (end - f) << "\" height=\"" << side << "\" fill=\""
        << (covered[f] ? (floor[f].navigable ? "#a6ddc2" : "#d2e9dd") :
    (floor[f].navigable ? "#ee7b70" : "#eab661")) << "\" opacity=\".72\"/>\n";
    f = end;
  }
  out << "</g>";
  // Compress raster rows into SVG runs, retaining occupied versus unknown distinction.
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ) {
      const auto category = [](uint8_t p) {return p > 229 ? 0 : (p < 90 ? 1 : 2);};
      const int kind = category(grid.pixels[y * grid.width + x]);
      int end = x + 1;
      while (end < grid.width && category(grid.pixels[y * grid.width + end]) == kind) {++end;}
      if (kind) {
        out << "<rect x=\"" << 50 + x * grid.resolution * scale << "\" y=\""
            << 65 + y * grid.resolution * scale << "\" width=\"" <<
          (end - x) * grid.resolution * scale
            << "\" height=\"" << grid.resolution * scale + 0.05 << "\" fill=\""
            << (kind == 1 ? "#283441" : "#b6bbc1") << "\"/>\n";
      }
      x = end;
    }
  }
  for (std::size_t i = 1; i < route.size(); ++i) {
    if (executed) {break;}
    out << "<line x1=\"" << sx(route[i - 1].x) << "\" y1=\"" << sy(route[i - 1].y)
        << "\" x2=\"" << sx(route[i].x) << "\" y2=\"" << sy(route[i].y)
        <<
      "\" stroke=\"#34669a\" stroke-width=\"1.2\" stroke-dasharray=\"4 3\" "
      "opacity=\".65\" marker-end=\"url(#arrow)\"/>\n";
  }
  std::vector<Point> label_centers;
  for (std::size_t i = 0; i < route.size(); ++i) {
    const double x = sx(route[i].x), y = sy(route[i].y);
    const double yaw = headings[i];
    if (executed) {
      out << "<circle cx=\"" << x << "\" cy=\"" << y
          << "\" r=\"1.8\" fill=\"#175b9b\"/><line x1=\"" << x << "\" y1=\"" << y
          << "\" x2=\"" << x + 8 * std::cos(yaw) << "\" y2=\"" << y - 8 * std::sin(yaw)
          << "\" stroke=\"#175b9b\" stroke-width=\"1\"/>\n";
      continue;
    }
    Point label{x, y};
    bool placed = false;
    for (double radius : {0.0, 20.0, 28.0, 38.0, 48.0}) {
      for (int direction = 0; direction < 8; ++direction) {
        const double angle = direction * sc::kPi / 4;
        const Point candidate{x + radius * std::cos(angle), y + radius * std::sin(angle)};
        if (candidate.x < 61 || candidate.x > sx(15.08) - 11 ||
          candidate.y < 76 || candidate.y > sy(-25.0) - 11) {continue;}
        if (std::none_of(label_centers.begin(), label_centers.end(),
          [candidate](Point other) {return dist(candidate, other) < 22;}))
        {
          label = candidate;
          placed = true;
          break;
        }
      }
      if (placed) {break;}
    }
    label_centers.push_back(label);
    if (dist(label, {x, y}) > 1.0) {
      out << "<line x1=\"" << x << "\" y1=\"" << y << "\" x2=\"" << label.x
          << "\" y2=\"" << label.y << "\" stroke=\"#175b9b\" stroke-width=\"1\"/>"
          << "<circle cx=\"" << x << "\" cy=\"" << y << "\" r=\"2\" fill=\"#175b9b\"/>";
    }
    if (position_tolerances[i] <= 0.05) {
      out << "<circle cx=\"" << label.x << "\" cy=\"" << label.y <<
        "\" r=\"11\" fill=\"none\" stroke=\"#7b3fac\" stroke-width=\"2\"/>";
    }
    out << "<circle cx=\"" << label.x << "\" cy=\"" << label.y <<
      "\" r=\"8.5\" fill=\"#fff\" stroke=\"#175b9b\" stroke-width=\"1.4\"/>"
        << "<text x=\"" << label.x << "\" y=\"" << label.y + 3 <<
      "\" font-family=\"sans-serif\" font-size=\"8\" text-anchor=\"middle\" fill=\"#103f72\">" <<
      i + 1 << "</text>"
        << "<line x1=\"" << x + 10 * std::cos(yaw) << "\" y1=\"" << y - 10 * std::sin(yaw)
        << "\" x2=\"" << x + 21 * std::cos(yaw) << "\" y2=\"" << y - 21 * std::sin(yaw)
        << "\" stroke=\"#175b9b\" stroke-width=\"1.4\" marker-end=\"url(#arrow)\"/>\n";
  }
  out << "<g font-family=\"sans-serif\" fill=\"#152c40\" font-size=\"13\">"
      << "<text x=\"746\" y=\"85\" font-size=\"17\">How to read this map</text>"
      << "<text x=\"746\" y=\"115\">"
      << (executed ? "Blue dots: accepted source-image poses" :
  "Numbers: stop order; leaders to goal")
      << "</text><text x=\"746\" y=\"139\">"
      << (executed ? "Arrows: recorded image-time yaw" : "Small arrows: first viewing yaw")
      << "</text><text x=\"746\" y=\"163\">"
      << (executed ? "One sector per accepted source image" : "Each stop: 8 stationary views")
      << "</text><text x=\"746\" y=\"184\">"
      << (executed ? "Invalid/missing views earn no credit" : "45° apart; 71.6° camera FOV")
      << "</text>"
      << "<text x=\"746\" y=\"216\">Green: visible safe floor</text>"
      << "<text x=\"746\" y=\"238\">Pale green: visible edge floor</text>"
      << "<text x=\"746\" y=\"260\">Red: unseen safe-floor samples</text>"
      << "<text x=\"746\" y=\"282\">Amber: unseen low-clearance floor</text>"
      << "<text x=\"746\" y=\"304\">Gray: unknown; dark: occupied</text>"
      << "<text x=\"746\" y=\"320\">"
      << (executed ? "No transit paths are inferred" : "Dashed links show sequence;")
      << "</text><text x=\"746\" y=\"341\">"
      << (executed ? "from stationary image poses." : "Nav2 must plan around shelves.")
      << "</text>"
      << "<text x=\"746\" y=\"375\">No people or truth positions used.</text>"
      << "<text x=\"746\" y=\"405\">2D sampled visibility does not prove</text>"
      << "<text x=\"746\" y=\"426\">full-body recognition success.</text>"
      << "<text x=\"746\" y=\"928\">"
      << (executed ? "Metrics use recorded image poses." : "Metrics use exact planned headings.")
      << "</text>"
      << "<text x=\"746\" y=\"950\">Scan gate: actual yaw ±10°.</text>"
      << "<text x=\"746\" y=\"972\">0.5 s settle; 2 s dwell in sim time,</text>"
      << "<text x=\"746\" y=\"994\">plus ≥2 new processed images.</text>"
      << "<text x=\"746\" y=\"1020\">"
      << (executed ? "At least 2 distinct post-settle images." :
  "Purple rings: arrival gate ≤0.05 m.")
      << "</text><text x=\"746\" y=\"1042\">"
      << (executed ? "Only validated view records count." : "Other stops: 0.25 m arrival gate.")
      << "</text>"
      << "<text x=\"746\" y=\"1080\">" << std::fixed << std::setprecision(3)
      << 100.0 * visible_samples / floor.size() << "% sampled known-free floor.</text>"
      << "<text x=\"746\" y=\"1102\">" << gap_samples << " missed samples; "
      << gap_samples * std::pow(sample_step * grid.resolution, 2) << " m².</text>"
      << "<text x=\"746\" y=\"1124\">Full coverage remains unproven.</text>"
      <<
    "<path d=\"M805,545 L805,470 L796,486 M805,470 L814,486\" "
    "fill=\"none\" stroke=\"#152c40\" stroke-width=\"2\"/>"
      << "<text x=\"796\" y=\"459\">+y</text><text x=\"784\" y=\"570\">North</text>"
      <<
    "<path d=\"M760,615 h110 m-110,-5 v10 m110,-10 v10\" stroke=\"#152c40\" stroke-width=\"2\"/>"
      << "<text x=\"804\" y=\"640\">5 m</text>"
      <<
    "<circle cx=\"820\" cy=\"780\" r=\"60\" stroke=\"#175b9b\" fill=\"none\" "
    "stroke-dasharray=\"3 3\"/>"
      <<
    "<path d=\"M820,780 L868.7,745.0 A60,60 0 0 1 868.7,815.0 Z\" "
    "fill=\"#a6ddc2\" opacity=\".8\"/>";
  for (std::size_t h = 0; h < (executed ? 1U : sc::kScanOffsetsRad.size()); ++h) {
    const double heading = sc::kScanOffsetsRad[h];
    out << "<line x1=\"820\" y1=\"780\" x2=\"" << 820 + 60 * std::cos(heading)
        << "\" y2=\"" << 780 - 60 * std::sin(heading)
        << "\" stroke=\"#175b9b\" marker-end=\"url(#arrow)\"/>";
  }
  out << "<text x=\"752\" y=\"870\">"
      << (executed ? "One image: one viewing heading" : "One stop: eight viewing headings")
      << "</text>"
      << "<text x=\"766\" y=\"892\">Green sector: one 71.6° view</text>";
  for (double x : {-10.0, -5.0, 0.0, 5.0, 10.0}) {
    out << "<text x=\"" << sx(x) <<
      "\" y=\"1188\" text-anchor=\"middle\" font-size=\"11\">" << x << "</text>";
  }
  for (double y : {-20.0, -10.0, 0.0, 10.0, 20.0}) {
    out << "<text x=\"44\" y=\"" << sy(y) + 4 <<
      "\" text-anchor=\"end\" font-size=\"11\">" << y << "</text>";
  }
  out << "<text x=\"655\" y=\"1188\" font-size=\"11\">x (m)</text>"
      << "<text x=\"12\" y=\"76\" font-size=\"11\">y (m)</text>"
      << "<text x=\"48\" y=\"1205\">Sampling: " << sample_step * grid.resolution
      <<
    " m grid of ALL known-free floor; robot targets require 0.45 m clearance; "
    "unknown/occupied occlude.</text></g></svg>\n";
}

std::vector<bool> executed_floor_visibility(
  const Grid & grid, const std::vector<FloorPoint> & floor,
  const std::vector<ExecutedImage> & images, int sample_step = 1)
{
  std::vector<bool> covered(floor.size());
  std::vector<int> samples(grid.pixels.size(), -1);
  for (std::size_t f = 0; f < floor.size(); ++f) {
    samples[floor[f].index] = static_cast<int>(f);
  }
  const auto first_sample = [sample_step](int lower) {
      const int offset = sample_step / 2;
      return lower <= offset ? offset :
             offset + ((lower - offset + sample_step - 1) / sample_step) * sample_step;
    };
  for (const auto & image : images) {
    const double reach = sc::kUsableRangeM + 0.0596;
    const int xmin = std::max(0, static_cast<int>(std::floor(
          (image.x - reach - grid.origin_x) / grid.resolution)));
    const int xmax = std::min(grid.width - 1, static_cast<int>(std::floor(
          (image.x + reach - grid.origin_x) / grid.resolution)));
    const int ymin = std::max(0, grid.height - 1 - static_cast<int>(std::floor(
          (image.y + reach - grid.origin_y) / grid.resolution)));
    const int ymax = std::min(grid.height - 1, grid.height - 1 - static_cast<int>(std::floor(
          (image.y - reach - grid.origin_y) / grid.resolution)));
    for (int y = first_sample(ymin); y <= ymax; y += sample_step) {
      for (int x = first_sample(xmin); x <= xmax; x += sample_step) {
        const int f = samples[y * grid.width + x];
        if (f >= 0 && !covered[f] && single_view_visible(grid, {image.x, image.y},
          image.yaw, floor[f].p, sc::kUsableRangeM)) {covered[f] = true;}
      }
    }
  }
  return covered;
}

std::string csv_field(const std::string & value)
{
  std::string result = "\"";
  for (char c : value) {
    result += c == '"' ? "\"\"" : std::string(1, c);
  }
  return result + '"';
}

// Independent offline replay of serialized image-time view evidence. No camera
// headings are invented: each accepted source image supplies exactly one sector.
[[maybe_unused]] int executed_main(int argc, char ** argv)
{
  if (argc < 3 || argc > 7) {
    throw std::runtime_error("usage: coverage_map --executed MISSION.json "
      "[MAP.pgm] [SVG-or--] [sample_step=1] [output_prefix]");
  }
  const std::string mission_path = argv[2];
  const std::string map_path = argc > 3 ? argv[3] :
    "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";
  const std::string svg_path = argc > 4 ? argv[4] : "";
  const int sample_step = argc > 5 ? std::stoi(argv[5]) : 1;
  if (sample_step < 1 || sample_step > 50) {throw std::runtime_error("invalid sample step");}
  const std::string prefix = argc > 6 ? argv[6] : mission_path + ".executed-coverage";
  std::ifstream input(mission_path, std::ios::binary);
  if (!input) {throw std::runtime_error("cannot read mission JSON");}
  std::ostringstream bytes;
  bytes << input.rdbuf();
  if (input.bad()) {throw std::runtime_error("failed reading mission JSON");}
  const std::string mission_bytes = bytes.str();
  const Json mission = Json::parse(mission_bytes);
  Grid grid(map_path);
  const auto evidence = executed_evidence(mission, grid);
  const auto component = grid.connected({2.12, -21.3}, sc::kPlanningClearanceM);
  std::vector<FloorPoint> floor;
  for (int y = sample_step / 2; y < grid.height; y += sample_step) {
    for (int x = sample_step / 2; x < grid.width; x += sample_step) {
      const int i = y * grid.width + x;
      if (grid.free(x, y)) {floor.push_back({grid.point(i), i, component[i] != 0});}
    }
  }
  const auto covered = executed_floor_visibility(grid, floor, evidence.images, sample_step);
  std::size_t seen = 0, safe = 0, safe_seen = 0, below_clearance = 0;
  for (std::size_t f = 0; f < floor.size(); ++f) {
    seen += covered[f];
    safe += floor[f].navigable;
    safe_seen += covered[f] && floor[f].navigable;
  }
  for (const auto & image : evidence.images) {
    below_clearance += image.clearance < sc::kPlanningClearanceM;
  }
  const double spacing = sample_step * grid.resolution, area = spacing * spacing;
  const auto counts = [area](std::size_t visible, std::size_t total) {
      return Json{{"visible", visible}, {"total", total},
      {"gap_area_m2", (total - visible) * area}};
    };
  Json rejected = Json::array();
  for (std::size_t i = 0; i < evidence.views.size(); ++i) {
    const auto & view = evidence.views[i];
    if (!view.accepted) {
      rejected.push_back({{"record", i}, {"waypoint", view.waypoint},
          {"heading", view.heading}, {"reason", view.reason}});
    }
  }
  const auto declared_misses = mission.value("missed_views", Json::array());
  Json metrics = {
    {"schema_version", 1}, {"coverage_kind", "executed_image_time_single_sectors"},
    {"source_mission_path", std::filesystem::absolute(mission_path).lexically_normal().string()},
    {"mission_sha256", sha256(mission_bytes)},
    {"source_identity", mission.value("source_identity", Json::object())},
    {"mission_mode", evidence.mode}, {"mission_status", evidence.status},
    {"full_mode", evidence.mode == "full"}, {"full_route_requested", evidence.full_route_requested},
    {"waypoints", evidence.requested_waypoints},
    {"requested_waypoints", evidence.requested_waypoints},
    {"achieved_waypoints", evidence.achieved_waypoints},
    {"partially_or_fully_scanned_waypoints", evidence.recorded_waypoints},
    {"requested_views", evidence.requested_views}, {"achieved_views", evidence.achieved_views},
    {"missed_views", evidence.requested_views - evidence.achieved_views},
    {"recorded_view_records", evidence.views.size()}, {"rejected_view_records", rejected},
    {"reported_views_completed", mission.value("views_completed", Json())},
    {"declared_missed_view_records", declared_misses},
    {"accepted_source_images", evidence.images.size()},
    {"image_poses_below_planning_clearance", below_clearance},
    {"metadata_validation_errors", evidence.metadata_errors},
    {"view_validation_complete", evidence.achieved_views == evidence.requested_views &&
      evidence.metadata_errors.empty()},
    {"minimum_range_m", sc::kMinimumUsableRangeM}, {"maximum_range_m", sc::kUsableRangeM},
    {"minimum_optical_depth_m", sc::kMinimumUsableOpticalDepthM},
    {"horizontal_fov_rad", sc::kHorizontalFovRad}, {"sample_spacing_m", spacing},
    {"all_known_free", counts(seen, floor.size())},
    {"reachable_safe", counts(safe_seen, safe)},
    {"edge_or_disconnected", counts(seen - safe_seen, floor.size() - safe)},
    {"full_coverage", false}, {"coverage_status", "partial_or_unproven"},
    {"verification_scope", "Serialized image-time scan gates and 2D point visibility; "
      "continuous stationary motion, whole-body visibility and recognition are not proved."}};
  std::ofstream json(prefix + "-metrics.json"), summary(prefix + "-coverage.csv"),
  gaps(prefix + "-gaps.csv"), views(prefix + "-views.csv"), images(prefix + "-image-poses.csv");
  if (!json || !summary || !gaps || !views || !images) {
    throw std::runtime_error("cannot write executed coverage outputs");
  }
  json << metrics.dump(2) << '\n';
  summary << "target_set,visible,total,gap_area_m2,sample_spacing_m\n" << std::setprecision(12);
  for (const std::string key : {"all_known_free", "reachable_safe", "edge_or_disconnected"}) {
    const auto & value = metrics.at(key);
    summary << key << ',' << value.at("visible") << ',' << value.at("total") << ','
            << value.at("gap_area_m2") << ',' << spacing << '\n';
  }
  gaps << "target_x_m,target_y_m,reachable_safe,sample_spacing_m,sampled_area_m2,"
    "conservative_target_clearance_m\n" << std::setprecision(12);
  for (std::size_t f = 0; f < floor.size(); ++f) {
    if (!covered[f]) {
      gaps << floor[f].p.x << ',' << floor[f].p.y << ',' << floor[f].navigable << ','
           << spacing << ',' << area << ',' << grid.point_clearance(floor[f].p) << '\n';
    }
  }
  views << "record,waypoint,heading,accepted,reason,declared_images,distinct_images,"
    "credited_images,max_xy_error_m,max_yaw_error_rad,min_image_clearance_m\n"
        << std::setprecision(12);
  for (std::size_t i = 0; i < evidence.views.size(); ++i) {
    const auto & view = evidence.views[i];
    views << i << ',' << view.waypoint << ',' << view.heading << ',' << view.accepted << ','
          << csv_field(view.reason) << ',' << view.declared_images << ',' << view.distinct_images
          << ',' << view.images.size() << ',' << view.max_xy_error << ','
          << view.max_yaw_error << ',';
    if (std::isfinite(view.min_clearance)) {views << view.min_clearance;}
    views << '\n';
  }
  images << "waypoint,heading,source_ns,x_m,y_m,yaw_rad,linear_speed_m_s,"
    "angular_speed_rad_s,conservative_base_clearance_m\n" << std::setprecision(17);
  std::vector<Point> actual;
  std::vector<double> headings, tolerances;
  for (const auto & image : evidence.images) {
    images << image.waypoint << ',' << image.heading << ',' << image.source_ns << ',' << image.x
           << ',' << image.y << ',' << image.yaw << ',' << image.linear_speed << ','
           << image.angular_speed << ',' << image.clearance << '\n';
    actual.push_back({image.x, image.y});
    headings.push_back(image.yaw);
    tolerances.push_back(0.0);
  }
  if (!svg_path.empty() && svg_path != "-") {
    svg(svg_path, grid, actual, floor, covered, sc::kUsableRangeM, sample_step,
      headings, tolerances, true);
  }
  json.flush(); summary.flush(); gaps.flush(); views.flush(); images.flush();
  if (!json || !summary || !gaps || !views || !images) {
    throw std::runtime_error("failed writing executed coverage outputs");
  }
  std::cout << "executed_views=" << evidence.achieved_views << '/' << evidence.requested_views
            << " waypoints_with_all_eight_views=" << evidence.achieved_waypoints << '/'
            << evidence.requested_waypoints << " accepted_source_images=" << evidence.images.size()
            << " all_free_visible=" << seen << '/' << floor.size() << " gap_m2="
            << (floor.size() - seen) * area << " full_coverage=false\n";
  return 0;
}
}  // namespace

#ifndef SEARCH_COVERAGE_MAP_NO_MAIN
int main(int argc, char ** argv)
{
  try {
    if (argc > 1 && std::string(argv[1]) == "--executed") {return executed_main(argc, argv);}
    const std::string map_path = argc > 1 ? argv[1] :
      "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";
    const double range = argc > 2 ? std::stod(argv[2]) : sc::kUsableRangeM;
    if (!std::isfinite(range) || range <= sc::kMinimumUsableRangeM) {
      throw std::runtime_error("maximum range must exceed minimum usable person range");
    }
    const std::string mode = argc > 3 ? argv[3] : "--check";
    if (mode != "--generate" && mode != "--check" && mode != "--audit-gaps" &&
      mode != "--sensitivity")
    {
      throw std::runtime_error("expected --check, --generate, --audit-gaps or --sensitivity");
    }
    const bool make_route = mode == "--generate";
    const std::string svg_path = argc > 4 ? argv[4] : "";
    const int sample_step = argc > 5 ? std::stoi(argv[5]) : 10;
    if (sample_step < 1 || sample_step > 50) {throw std::runtime_error("invalid sample step");}
    const double sample_area = std::pow(sample_step * 0.03, 2);
    Grid grid(map_path);
    auto component = grid.connected({2.12, -21.3}, sc::kPlanningClearanceM);
    std::vector<FloorPoint> floor;
    std::size_t free_count = 0, occupied_count = 0, unknown_count = 0, safe_count = 0;
    for (std::size_t i = 0; i < grid.pixels.size(); ++i) {
      if (grid.pixels[i] > 229) {++free_count;} else if (grid.pixels[i] < 90) {
        ++occupied_count;
      } else {++unknown_count;}
      if (grid.safe(static_cast<int>(i), sc::kPlanningClearanceM)) {++safe_count;}
    }
    for (int y = sample_step / 2; y < grid.height; y += sample_step) {
      for (int x = sample_step / 2; x < grid.width; x += sample_step) {
        const int i = y * grid.width + x;
        if (grid.free(x, y)) {floor.push_back({grid.point(i), i, component[i] != 0});}
      }
    }
    std::vector<Point> route;
    if (make_route) {route = generate(grid, component, floor, range);} else {
      for (const auto & w : sc::warehouse_waypoints()) {
        route.push_back({w.x, w.y});
      }
    }
    std::vector<bool> covered(floor.size());
    std::vector<double> headings;
    std::vector<double> position_tolerances;
    std::size_t valid = 0;
    double min_clearance = 1000;
    for (std::size_t r = 0; r < route.size(); ++r) {
      const Point w = route[r];
      const Point next = r + 1 < route.size() ? route[r + 1] : Point{2.12, -21.3};
      const double yaw = make_route ? std::atan2(next.y - w.y, next.x - w.x) :
        sc::warehouse_waypoints()[r].yaw;
      headings.push_back(yaw);
      position_tolerances.push_back(make_route ? 0.25 :
        sc::warehouse_waypoints()[r].position_tolerance_m);
      const int i = grid.index(w);
      if (i >= 0 && component[i] && grid.point_clearance(w) >= sc::kPlanningClearanceM) {
        ++valid; min_clearance = std::min(min_clearance, grid.point_clearance(w));
      }
      for (std::size_t f = 0; f < floor.size(); ++f) {
        if (!covered[f] && view_visible(grid, w, yaw, floor[f].p, range)) {covered[f] = true;}
      }
    }
    const std::size_t seen = std::count(covered.begin(), covered.end(), true);
    std::vector<uint8_t> near_only_gap(grid.pixels.size());
    std::size_t near_gap_count = 0;
    for (std::size_t f = 0; f < floor.size(); ++f) {
      if (covered[f]) {continue;}
      for (std::size_t r = 0; r < route.size(); ++r) {
        if (view_visible(grid, route[r], headings[r], floor[f].p, range, 0.0, 0.0)) {
          near_only_gap[floor[f].index] = 1;
          ++near_gap_count;
          break;
        }
      }
    }
    std::size_t safe_samples = 0, safe_seen = 0;
    for (std::size_t f = 0; f < floor.size(); ++f) {
      if (floor[f].navigable) {++safe_samples; if (covered[f]) {++safe_seen;}}
    }
    const std::size_t component_count = std::count(component.begin(), component.end(), uint8_t{1});
    Point component_low{1000, 1000}, component_high{-1000, -1000};
    for (std::size_t i = 0; i < component.size(); ++i) {
      if (!component[i]) {continue;}
      const Point p = grid.point(static_cast<int>(i));
      component_low.x = std::min(component_low.x, p.x);
      component_low.y = std::min(component_low.y, p.y);
      component_high.x = std::max(component_high.x, p.x);
      component_high.y = std::max(component_high.y, p.y);
    }
    std::cout << std::fixed << std::setprecision(3)
              << "map=" << grid.width << "x" << grid.height << " resolution=" << grid.resolution
              << " free_m2=" << free_count * 0.0009 << " occupied_m2=" << occupied_count * 0.0009
              << " unknown_m2=" << unknown_count * 0.0009 << "\n"
              << "safe_m2=" << safe_count * 0.0009 << " connected_m2=" << component_count * 0.0009
              << " disconnected_safe_m2=" << (safe_count - component_count) * 0.0009 << "\n"
              << "connected_bbox=[" << component_low.x << "," << component_low.y << ","
              << component_high.x << "," << component_high.y << "]\n"
              << "min_range=" << sc::kMinimumUsableRangeM << " max_range=" << range
              << " min_optical_depth=" << sc::kMinimumUsableOpticalDepthM
              << " waypoints=" << route.size() << " valid=" << valid
              << " min_clearance=" << min_clearance << "\n"
              << "all_free_covered=" << seen << "/" << floor.size()
              << " percent=" << 100.0 * seen / floor.size() << " gap_m2_approx="
              << (floor.size() - seen) * sample_area << "\n"
              << "reachable_safe_covered=" << safe_seen << "/" << safe_samples
              << " percent=" << 100.0 * safe_seen / safe_samples << " gap_m2_approx="
              << (safe_samples - safe_seen) * sample_area << "\n"
              << "edge_floor_covered=" << seen - safe_seen << "/" << floor.size() - safe_samples
              << " percent=" << 100.0 * (seen - safe_seen) / (floor.size() - safe_samples)
              << " gap_m2_approx=" <<
      ((floor.size() - safe_samples) - (seen - safe_seen)) * sample_area << "\n"
              << "gap_removed_if_near_cutoff_ignored=" << near_gap_count
              << " area_approx=" << near_gap_count * sample_area << "\n";
    // Connected clusters of the sampled residuals, useful for honest gap notes.
    std::vector<uint8_t> gaps(grid.pixels.size());
    for (std::size_t f = 0; f < floor.size(); ++f) {
      if (!covered[f]) {
        gaps[floor[f].index] = 1;
      }
    }
    std::size_t cluster_id = 0;
    for (std::size_t f = 0; f < floor.size(); ++f) {
      const int first = floor[f].index;
      if (!gaps[first]) {continue;}
      std::vector<int> cluster{first};
      std::size_t safe_gap_samples = 0;
      std::size_t near_gap_samples = 0;
      gaps[first] = 0;
      Point low = grid.point(first), high = low;
      for (std::size_t q = 0; q < cluster.size(); ++q) {
        const int i = cluster[q];
        if (component[i]) {++safe_gap_samples;}
        if (near_only_gap[i]) {++near_gap_samples;}
        const Point p = grid.point(i);
        low.x = std::min(low.x, p.x); low.y = std::min(low.y, p.y);
        high.x = std::max(high.x, p.x); high.y = std::max(high.y, p.y);
        for (int dy : {-sample_step, 0, sample_step}) {
          for (int dx : {-sample_step, 0, sample_step}) {
            const int x = i % grid.width + dx, y = i / grid.width + dy;
            if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) {continue;}
            const int next = y * grid.width + x;
            if (gaps[next]) {gaps[next] = 0; cluster.push_back(next);}
          }
        }
      }
      std::cout << "gap_cluster=" << ++cluster_id << " samples=" << cluster.size()
                << " safe_samples=" << safe_gap_samples
                << " near_cutoff_samples=" << near_gap_samples
                << " area_approx=" << cluster.size() * sample_area << " bbox=[" << low.x << ","
                << low.y << "," << high.x << "," << high.y << "]\n";
    }
    if (make_route) {
      for (std::size_t i = 0; i < route.size(); ++i) {
        const Point next = i + 1 < route.size() ? route[i + 1] : Point{2.12, -21.3};
        std::cout << "    {" << route[i].x << ", " << route[i].y << ", "
                  << std::atan2(next.y - route[i].y, next.x - route[i].x) << "},\n";
      }
    }
    if (mode == "--audit-gaps") {
      if (svg_path.empty()) {throw std::runtime_error("candidate audit needs CSV output path");}
      audit_gaps(svg_path, grid, component, floor, covered, range,
        argc > 6 ? std::stoi(argv[6]) : 5, argc > 7 ? std::stoi(argv[7]) : 4,
        argc > 8 && std::stoi(argv[8]) != 0, argc > 9 ? std::stod(argv[9]) : 0.0);
    } else if (mode == "--sensitivity") {
      if (svg_path.empty()) {throw std::runtime_error("sensitivity needs CSV output path");}
      pose_sensitivity(svg_path, grid, floor, range);
    } else if (!svg_path.empty()) {
      svg(svg_path, grid, route, floor, covered, range, sample_step, headings, position_tolerances);
    }
    if (mode == "--check" && argc > 6) {
      const std::string prefix = argv[6];
      std::ofstream waypoints(prefix + "-waypoints.csv"), residuals(prefix + "-gaps.csv");
      if (!waypoints || !residuals) {throw std::runtime_error("cannot write coverage CSVs");}
      waypoints << "waypoint,x_m,y_m,first_yaw_rad,position_tolerance_m,"
        "conservative_goal_clearance_m\n" << std::setprecision(12);
      for (std::size_t r = 0; r < route.size(); ++r) {
        waypoints << r + 1 << ',' << route[r].x << ',' << route[r].y << ',' << headings[r]
                  << ',' << position_tolerances[r] << ',' << grid.point_clearance(route[r]) << '\n';
      }
      residuals << "target_x_m,target_y_m,reachable_safe,visible_ignoring_near_cutoff,"
        "sample_spacing_m,sampled_area_m2,conservative_target_clearance_m,"
        "clearance_safe_disconnected,exact_target_clearance_m\n" << std::setprecision(12);
      for (std::size_t f = 0; f < floor.size(); ++f) {
        if (!covered[f]) {
          residuals << floor[f].p.x << ',' << floor[f].p.y << ',' << floor[f].navigable
                    << ',' << static_cast<int>(near_only_gap[floor[f].index]) << ','
                    << sample_step * grid.resolution << ',' << sample_area << ','
                    << grid.point_clearance(floor[f].p) << ',' <<
            (grid.safe(floor[f].index, sc::kPlanningClearanceM) && !floor[f].navigable) << ',' <<
            grid.exact_point_clearance(floor[f].p) << '\n';
        }
      }
    }
    if (mode == "--check" && argc > 7) {
      std::ofstream metrics(argv[7]);
      if (!metrics) {throw std::runtime_error("cannot write coverage metrics JSON");}
      metrics << std::setprecision(12)
              << "{\n  \"waypoints\": " << route.size()
              << ",\n  \"minimum_range_m\": " << sc::kMinimumUsableRangeM
              << ",\n  \"maximum_range_m\": " << range
              << ",\n  \"minimum_optical_depth_m\": " << sc::kMinimumUsableOpticalDepthM
              << ",\n  \"sample_spacing_m\": " << sample_step * grid.resolution
              << ",\n  \"all_known_free\": {\"visible\": " << seen
              << ", \"total\": " << floor.size() << ", \"gap_area_m2\": "
              << (floor.size() - seen) * sample_area << "},\n"
              << "  \"reachable_safe\": {\"visible\": " << safe_seen
              << ", \"total\": " << safe_samples << ", \"gap_area_m2\": "
              << (safe_samples - safe_seen) * sample_area << "},\n"
              << "  \"full_coverage\": false\n}\n";
    }
    return valid == route.size() ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << e.what() << "\n"; return 2;
  }
}
#endif  // SEARCH_COVERAGE_MAP_NO_MAIN
