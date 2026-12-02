// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__LOCALIZATION_QUALITY_HPP_
#define SEARCH__LOCALIZATION_QUALITY_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace search_localization
{

inline constexpr double kMaximumResidualDistanceM = 3.0;

// Restrict scan/map health rays to both the sensor interval and the declared
// quality domain. Endpoints are inclusive; malformed or nonfinite inputs fail.
bool in_scan_quality_range(
  double range, double sensor_min_m, double sensor_max_m, double quality_max_m);

struct Grid
{
  uint32_t width = 0;
  uint32_t height = 0;
  double resolution = 0;
  double origin_x = 0;
  double origin_y = 0;
  double origin_yaw = 0;
  std::vector<int8_t> data;
};

struct Hit
{
  double x;
  double y;
};

struct QualityPolicy
{
  std::size_t minimum_support = 40;
  double maximum_distance_m = kMaximumResidualDistanceM;
};

struct QualityMetrics
{
  bool sufficient = false;
  std::size_t finite_hits = 0;
  std::size_t known_hits = 0;
  std::size_t support = 0;
  std::size_t clipped_distances = 0;
  double median_m = 0;
  double p90_m = 0;
  std::string reason;
};

// Eight-connected chamfer distance from cell centers to occupied cell centers
// (occupancy >=65). The metric includes map-cell quantization and is a scan/map
// consistency diagnostic, not a guarantee of global localization accuracy.
class DistanceField
{
public:
  explicit DistanceField(const Grid & grid);
  QualityMetrics evaluate(
    const std::vector<Hit> & map_hits, const QualityPolicy & policy = {}) const;
  std::size_t occupied_cells() const {return occupied_cells_;}

private:
  bool locate(const Hit & hit, std::size_t & index) const;
  Grid grid_;
  std::vector<double> distance_m_;
  std::size_t occupied_cells_ = 0;
};

}  // namespace search_localization

#endif  // SEARCH__LOCALIZATION_QUALITY_HPP_
