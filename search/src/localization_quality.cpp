// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include "search/localization_quality.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace search_localization
{

bool in_scan_quality_range(
  double range, double sensor_min_m, double sensor_max_m, double quality_max_m)
{
  if (!std::isfinite(range) || !std::isfinite(sensor_min_m) ||
    !std::isfinite(sensor_max_m) || !std::isfinite(quality_max_m) ||
    range <= 0 || sensor_min_m < 0 || sensor_max_m < sensor_min_m || quality_max_m <= 0)
  {
    return false;
  }
  return range >= sensor_min_m && range <= std::min(sensor_max_m, quality_max_m);
}

DistanceField::DistanceField(const Grid & grid)
: grid_(grid)
{
  const uint64_t cells = static_cast<uint64_t>(grid.width) * grid.height;
  if (grid.width == 0 || grid.height == 0 || cells > 100000000ULL ||
    cells != grid.data.size() || !std::isfinite(grid.resolution) || grid.resolution <= 0 ||
    !std::isfinite(grid.origin_x) || !std::isfinite(grid.origin_y) ||
    !std::isfinite(grid.origin_yaw))
  {
    throw std::invalid_argument("Invalid localization-quality occupancy grid");
  }
  distance_m_.assign(grid.data.size(), std::numeric_limits<double>::infinity());
  using Entry = std::pair<double, std::size_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending;
  for (std::size_t i = 0; i < grid.data.size(); ++i) {
    if (grid.data[i] < -1 || grid.data[i] > 100) {
      throw std::invalid_argument("Occupancy values must be -1 or 0..100");
    }
    if (grid.data[i] >= 65) {
      distance_m_[i] = 0;
      pending.emplace(0, i);
      ++occupied_cells_;
    }
  }
  while (!pending.empty()) {
    const auto [distance, index] = pending.top();
    pending.pop();
    if (distance > distance_m_[index]) {continue;}
    const auto x = static_cast<int64_t>(index % grid.width);
    const auto y = static_cast<int64_t>(index / grid.width);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {continue;}
        const auto nx = x + dx, ny = y + dy;
        if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height) {continue;}
        const auto neighbor = static_cast<std::size_t>(ny) * grid.width + nx;
        const double cost = (dx && dy ? std::sqrt(2.0) : 1.0) * grid.resolution;
        const double candidate = distance + cost;
        if (candidate < distance_m_[neighbor]) {
          distance_m_[neighbor] = candidate;
          pending.emplace(candidate, neighbor);
        }
      }
    }
  }
}

bool DistanceField::locate(const Hit & hit, std::size_t & index) const
{
  if (!std::isfinite(hit.x) || !std::isfinite(hit.y)) {return false;}
  const double cosine = std::cos(grid_.origin_yaw), sine = std::sin(grid_.origin_yaw);
  const double dx = hit.x - grid_.origin_x, dy = hit.y - grid_.origin_y;
  const double column = std::floor((cosine * dx + sine * dy) / grid_.resolution);
  const double row = std::floor((-sine * dx + cosine * dy) / grid_.resolution);
  if (!std::isfinite(column) || !std::isfinite(row) || column < 0 || row < 0 ||
    column >= grid_.width || row >= grid_.height)
  {
    return false;
  }
  index = static_cast<std::size_t>(row) * grid_.width + static_cast<std::size_t>(column);
  return true;
}

QualityMetrics DistanceField::evaluate(
  const std::vector<Hit> & map_hits, const QualityPolicy & policy) const
{
  if (policy.minimum_support == 0 || !std::isfinite(policy.maximum_distance_m) ||
    policy.maximum_distance_m <= 0)
  {
    throw std::invalid_argument("Invalid localization-quality support/distance policy");
  }
  QualityMetrics result;
  result.median_m = result.p90_m = std::numeric_limits<double>::infinity();
  std::vector<double> distances;
  distances.reserve(map_hits.size());
  for (const auto & hit : map_hits) {
    if (!std::isfinite(hit.x) || !std::isfinite(hit.y)) {continue;}
    ++result.finite_hits;
    std::size_t index;
    if (!locate(hit, index) || grid_.data[index] < 0) {continue;}
    ++result.known_hits;
    if (!std::isfinite(distance_m_[index])) {continue;}
    const double distance = distance_m_[index];
    if (distance > policy.maximum_distance_m) {++result.clipped_distances;}
    distances.push_back(std::min(distance, policy.maximum_distance_m));
  }
  result.support = distances.size();
  if (occupied_cells_ == 0) {
    result.reason = "no_occupied_map_cells";
  } else if (result.support < policy.minimum_support) {
    result.reason = "insufficient_known_finite_hits";
  } else {
    result.sufficient = true;
    result.reason = "supported_scan_map_residual";
  }
  // Do not discard high residuals: dynamic obstacles or a misplaced pose must
  // remain visible in the statistics. Only a documented numerical cap applies.
  if (!distances.empty()) {
    std::sort(distances.begin(), distances.end());
    const auto middle = distances.size() / 2;
    result.median_m = distances.size() % 2 ? distances[middle] :
      (distances[middle - 1] + distances[middle]) / 2;
    const auto rank = static_cast<std::size_t>(std::ceil(0.9 * distances.size()));
    result.p90_m = distances[rank - 1];
  }
  return result;
}

}  // namespace search_localization
