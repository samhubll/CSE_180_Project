// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <limits>
#include "gtest/gtest.h"
#include "search/localization_startup.hpp"

namespace
{
const search::LocalizationPrior prior{1, 2, 0.3, "map", true, false};
search::LocalizationStartup progressing()
{
  search::LocalizationStartup guard;
  guard.observe_clock(1000000000, true, 0);
  guard.observe_clock(1100000000, true, 0.1);
  return guard;
}
}  // namespace

TEST(LocalizationStartup, UsesUpstreamNormalCovariance)
{
  EXPECT_DOUBLE_EQ(search::kInitialPositionVariance, 0.25);
  EXPECT_NEAR(search::kInitialYawVariance, 0.06853891945200942, 1e-15);
}
TEST(LocalizationStartup, RejectsNonfiniteConfiguredMean)
{
  for (int component = 0; component < 3; ++component) {
    auto bad = prior;
    if (component == 0) {bad.x = std::numeric_limits<double>::quiet_NaN();}
    if (component == 1) {bad.y = std::numeric_limits<double>::infinity();}
    if (component == 2) {bad.yaw = std::numeric_limits<double>::quiet_NaN();}
    EXPECT_FALSE(search::valid_startup_prior(bad));
  }
}
TEST(LocalizationStartup, RequiresMapSimulationAndDisabledAutomaticPose)
{
  auto bad = prior; bad.frame = "/map"; EXPECT_FALSE(search::valid_startup_prior(bad));
  bad = prior; bad.simulated_time = false; EXPECT_FALSE(search::valid_startup_prior(bad));
  bad = prior; bad.automatic_pose = true; EXPECT_FALSE(search::valid_startup_prior(bad));
}
TEST(LocalizationStartup, RequiresClockProgressNotMerelyNonzeroTime)
{
  search::LocalizationStartup guard;
  guard.observe_clock(100, true, 0);
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, 0));
  guard.observe_clock(100, true, 1);
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, 1));
}
TEST(LocalizationStartup, RefusesInactiveClockOrLifecycleAndUndiscoveredAmcl)
{
  auto guard = progressing();
  EXPECT_FALSE(guard.claim_publish(prior, false, true, false, .2));
  EXPECT_FALSE(guard.claim_publish(prior, true, false, false, .2));
  guard.observe_clock(1200000000, false, .2);
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, .2));
}
TEST(LocalizationStartup, RejectsExistingLocalizationAndPublishesAtMostOnce)
{
  auto guard = progressing();
  EXPECT_FALSE(guard.claim_publish(prior, true, true, true, .2));
  EXPECT_TRUE(guard.claim_publish(prior, true, true, false, .2));
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, .3));
}
TEST(LocalizationStartup, StalledClockAndRewindPreventPublication)
{
  auto guard = progressing();
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, 2.10001));
  guard.observe_clock(1000000000, true, 2.2);
  guard.observe_clock(1300000000, true, 2.3);
  EXPECT_TRUE(guard.clock_rewound());
  EXPECT_FALSE(guard.claim_publish(prior, true, true, false, 2.3));
}
TEST(LocalizationStartup, RejectsNegativeAndNonfiniteClockInputs)
{
  for (int bad = 0; bad < 3; ++bad) {
    auto guard = progressing();
    guard.observe_clock(bad == 0 ? -1 : 1200000000, true,
      bad == 1 ? -1 : bad == 2 ? std::numeric_limits<double>::quiet_NaN() : .2);
    EXPECT_FALSE(guard.claim_publish(prior, true, true, false, .3));
  }
}
TEST(LocalizationStartup, ResponseRequiresSourceAfterPublicationAndNotInFuture)
{
  std::array<double, 36> cov{}; cov[0] = cov[7] = .25; cov[35] = search::kInitialYawVariance;
  const std::array<double, 7> pose{1, 2, 0, 0, 0, 0, 1};
  EXPECT_FALSE(search::valid_initialization_response(9, 10, 20, "map", pose, cov));
  EXPECT_FALSE(search::valid_initialization_response(21, 10, 20, "map", pose, cov));
  EXPECT_TRUE(search::valid_initialization_response(21, 10, 21, "map", pose, cov));
  EXPECT_FALSE(search::valid_initialization_response(21, 10, 21, "odom", pose, cov));
}
TEST(LocalizationStartup, ResponseRejectsBadQuaternionFullPoseOrOffDiagonalCovariance)
{
  std::array<double, 36> cov{}; cov[0] = cov[7] = .25; cov[35] = search::kInitialYawVariance;
  const std::array<double, 7> pose{1, 2, 0, 0, 0, 0, 1};
  auto bad = pose; bad[3] = .5;
  EXPECT_FALSE(search::valid_initialization_response(21, 10, 21, "map", bad, cov));
  bad = pose; bad[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(search::valid_initialization_response(21, 10, 21, "map", bad, cov));
  cov[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(search::valid_initialization_response(21, 10, 21, "map", pose, cov));
}
