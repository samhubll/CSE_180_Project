// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "search/localization_quality.hpp"

namespace sl = search_localization;

namespace
{
sl::Grid map()
{
  sl::Grid grid;
  grid.width = 200;
  grid.height = 100;
  grid.resolution = 0.05;
  grid.origin_x = -5;
  grid.origin_y = -2.5;
  grid.data.assign(grid.width * grid.height, 0);
  for (std::size_t row = 0; row < grid.height; ++row) {
    grid.data[row * grid.width + 20] = 100;
  }
  return grid;
}

std::vector<sl::Hit> wall_hits(double translation = 0)
{
  std::vector<sl::Hit> hits;
  for (int i = 0; i < 60; ++i) {
    hits.push_back({-3.975 + translation, -1.475 + i * 0.05});
  }
  return hits;
}
}  // namespace

TEST(LocalizationQuality, ScanRangeIncludesOnlySensorAndQualityIntersection)
{
  EXPECT_TRUE(sl::in_scan_quality_range(0.1, 0.1, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(std::nextafter(0.1, 0.0), 0.1, 20, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(8, 0.1, 20, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(std::nextafter(8.0, 0.0), 0.1, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(std::nextafter(8.0, 20.0), 0.1, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(20, 0.1, 20, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(6, 0.1, 6, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(std::nextafter(6.0, 8.0), 0.1, 6, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(4, 4, 4, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(8, 8, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(4, 4, 20, 3));
}

TEST(LocalizationQuality, ScanRangeRejectsNonfiniteValuesInEveryArgument)
{
  for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    EXPECT_FALSE(sl::in_scan_quality_range(invalid, 0.1, 20, 8));
    EXPECT_FALSE(sl::in_scan_quality_range(4, invalid, 20, 8));
    EXPECT_FALSE(sl::in_scan_quality_range(4, 0.1, invalid, 8));
    EXPECT_FALSE(sl::in_scan_quality_range(4, 0.1, 20, invalid));
  }
}

TEST(LocalizationQuality, ScanRangeRejectsNonpositiveReturnsAndMalformedBounds)
{
  EXPECT_FALSE(sl::in_scan_quality_range(0, 0, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(-1, 0, 20, 8));
  EXPECT_TRUE(sl::in_scan_quality_range(std::numeric_limits<double>::min(), 0, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(4, -0.1, 20, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(4, 5, 4, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(4, 0, -1, 8));
  EXPECT_FALSE(sl::in_scan_quality_range(4, 0, 20, 0));
  EXPECT_FALSE(sl::in_scan_quality_range(4, 0, 20, -1));
  EXPECT_FALSE(sl::in_scan_quality_range(1, 0, 0, 8));
}

TEST(LocalizationQuality, AlignedScanHasSupportedSmallMapResidual)
{
  sl::DistanceField field(map());
  EXPECT_EQ(field.occupied_cells(), 100U);
  const auto quality = field.evaluate(wall_hits());
  EXPECT_TRUE(quality.sufficient);
  EXPECT_EQ(quality.finite_hits, 60U);
  EXPECT_EQ(quality.known_hits, 60U);
  EXPECT_EQ(quality.support, 60U);
  EXPECT_DOUBLE_EQ(quality.median_m, 0);
  EXPECT_DOUBLE_EQ(quality.p90_m, 0);
}

TEST(LocalizationQuality, TranslatedScanRaisesResidualWithoutTruthOrCovariance)
{
  sl::DistanceField field(map());
  const auto quality = field.evaluate(wall_hits(0.3));
  ASSERT_TRUE(quality.sufficient);
  EXPECT_NEAR(quality.median_m, 0.3, 1e-12);
  EXPECT_NEAR(quality.p90_m, 0.3, 1e-12);
  // A scan/map threshold is a separately declared controller policy. The
  // numerical helper reports disagreement rather than calling it accuracy.
  EXPECT_GT(quality.median_m, 0.20);
}

TEST(LocalizationQuality, UnknownOutsideAndNonfiniteHitsCannotSupplySupport)
{
  auto grid = map();
  grid.data[50 * grid.width + 40] = -1;
  sl::DistanceField field(grid);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto quality = field.evaluate({{-3.975, 0}, {-2.975, 0.025},
        {200, 0}, {nan, 0}, {0, std::numeric_limits<double>::infinity()}});
  EXPECT_FALSE(quality.sufficient);
  EXPECT_EQ(quality.finite_hits, 3U);
  EXPECT_EQ(quality.known_hits, 1U);
  EXPECT_EQ(quality.support, 1U);
  EXPECT_EQ(quality.reason, "insufficient_known_finite_hits");
}

TEST(LocalizationQuality, NoHitsOrNoMapObstaclesAreExplicitlyUnsupported)
{
  sl::DistanceField field(map());
  auto quality = field.evaluate({});
  EXPECT_FALSE(quality.sufficient);
  EXPECT_EQ(quality.support, 0U);
  EXPECT_TRUE(std::isinf(quality.median_m));
  auto grid = map();
  grid.data.assign(grid.data.size(), 0);
  sl::DistanceField empty(grid);
  quality = empty.evaluate(wall_hits());
  EXPECT_FALSE(quality.sufficient);
  EXPECT_EQ(quality.support, 0U);
  EXPECT_EQ(quality.known_hits, 60U);
  EXPECT_EQ(quality.reason, "no_occupied_map_cells");
}

TEST(LocalizationQuality, RotatedMapOriginAndDiagonalDistanceAreHandled)
{
  sl::Grid grid;
  grid.width = grid.height = 20;
  grid.resolution = 0.1;
  grid.origin_x = 10;
  grid.origin_y = 20;
  grid.origin_yaw = 3.14159265358979323846 / 2;
  grid.data.assign(400, 0);
  grid.data[5 * grid.width + 5] = 65;
  sl::DistanceField field(grid);
  const auto quality = field.evaluate({{10 - 0.65, 20 + 0.65}}, {1, 3.0});
  ASSERT_TRUE(quality.sufficient);
  EXPECT_NEAR(quality.median_m, std::sqrt(2.0) * 0.1, 1e-12);
  EXPECT_NEAR(quality.p90_m, std::sqrt(2.0) * 0.1, 1e-12);
}

TEST(LocalizationQuality, LargeOutliersRemainInP90AndAreOnlyNumericallyCapped)
{
  sl::DistanceField field(map());
  auto hits = wall_hits();
  for (std::size_t i = 0; i < 15; ++i) {
    hits[i].x += 5.0;
  }
  const auto quality = field.evaluate(hits);
  ASSERT_TRUE(quality.sufficient);
  EXPECT_DOUBLE_EQ(quality.median_m, 0);
  EXPECT_DOUBLE_EQ(quality.p90_m, 3.0);
  EXPECT_EQ(quality.clipped_distances, 15U);
  EXPECT_EQ(quality.support, 60U);
}

TEST(LocalizationQuality, SyntheticFarMapMismatchRemainsSeparateFromLocalQuality)
{
  // Synthetic scan/map diagnostic, not live localization or accuracy evidence.
  // A near wall agrees; a different angular sector's far wall is displaced
  // by 1 m relative to this fixed map. Keep those far residuals in a separate
  // full-range diagnostic instead of reducing the local health thresholds.
  sl::Grid grid;
  grid.width = 500;
  grid.height = 200;
  grid.resolution = 0.05;
  grid.origin_y = -2.5;
  grid.data.assign(grid.width * grid.height, 0);
  std::vector<sl::Hit> full_hits;
  std::vector<sl::Hit> local_hits;
  for (int i = 0; i < 40; ++i) {
    const auto row = static_cast<std::size_t>(30 + i);
    grid.data[row * grid.width + 80] = 100;
    const sl::Hit hit{(80 + 0.5) * grid.resolution,
      grid.origin_y + (row + 0.5) * grid.resolution};
    ASSERT_TRUE(sl::in_scan_quality_range(std::hypot(hit.x, hit.y), 0.1, 20, 8));
    full_hits.push_back(hit);
    local_hits.push_back(hit);
  }
  for (int i = 0; i < 20; ++i) {
    const auto row = static_cast<std::size_t>(130 + i);
    grid.data[row * grid.width + 240] = 100;
    const sl::Hit hit{(260 + 0.5) * grid.resolution,
      grid.origin_y + (row + 0.5) * grid.resolution};
    const double range = std::hypot(hit.x, hit.y);
    ASSERT_GT(range, 8);
    ASSERT_TRUE(sl::in_scan_quality_range(range, 0.1, 20, 20));
    ASSERT_FALSE(sl::in_scan_quality_range(range, 0.1, 20, 8));
    full_hits.push_back(hit);
  }

  sl::DistanceField field(grid);
  const auto full = field.evaluate(full_hits);
  const auto local = field.evaluate(local_hits);
  ASSERT_TRUE(full.sufficient);
  ASSERT_TRUE(local.sufficient);
  EXPECT_EQ(full.support, 60U);
  EXPECT_EQ(local.support, 40U);
  EXPECT_DOUBLE_EQ(full.median_m, 0);
  EXPECT_DOUBLE_EQ(local.median_m, full.median_m);
  EXPECT_NEAR(full.p90_m, 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(local.p90_m, 0);
  EXPECT_GT(full.p90_m, 0.50);
  EXPECT_LE(local.median_m, 0.20);
  EXPECT_LE(local.p90_m, 0.50);
  EXPECT_EQ(full.clipped_distances, 0U);
  EXPECT_EQ(local.clipped_distances, 0U);
}

TEST(LocalizationQuality, RejectsMalformedMapsAndPolicies)
{
  auto grid = map();
  grid.data.pop_back();
  EXPECT_THROW(sl::DistanceField invalid(grid), std::invalid_argument);
  grid = map();
  grid.resolution = 0;
  EXPECT_THROW(sl::DistanceField invalid(grid), std::invalid_argument);
  grid = map();
  grid.origin_yaw = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sl::DistanceField invalid(grid), std::invalid_argument);
  grid = map();
  grid.data[0] = -2;
  EXPECT_THROW(sl::DistanceField invalid(grid), std::invalid_argument);
  sl::DistanceField field(map());
  EXPECT_THROW(field.evaluate(wall_hits(), {0, 3}), std::invalid_argument);
  EXPECT_THROW(field.evaluate(wall_hits(), {40, -1}), std::invalid_argument);
}
