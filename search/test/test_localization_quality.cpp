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
