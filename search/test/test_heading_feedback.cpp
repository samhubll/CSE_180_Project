// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "search/heading_feedback.hpp"

namespace sm = search_mission;

TEST(HeadingFeedback, CapsSegmentsAndUsesSignedShortestMapHeading)
{
  sm::HeadingFeedback phase;
  phase.begin(10, 45);
  EXPECT_DOUBLE_EQ(*phase.next(10, 2, 0), sm::kMaximumHeadingSegmentRad);
  EXPECT_DOUBLE_EQ(*phase.next(11, -2, 0), -sm::kMaximumHeadingSegmentRad);
  EXPECT_NEAR(*phase.next(12, -3.1, 3.1), 0.083185307179586, 1e-12);
  EXPECT_NEAR(*phase.next(13, 3.1, -3.1), -0.083185307179586, 1e-12);
}

TEST(HeadingFeedback, SyntheticUnderturnIsRecomputedRatherThanSummingOdometryCommands)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45);
  double current = 0;
  const double target = -3.017468;
  // Synthetic diagnostic only: a fixed odometry scale is not a live guarantee.
  for (int i = 0; i < 8 && std::abs(target - current) > 0.10; ++i) {
    const auto segment = phase.next(i * 5, target, current);
    ASSERT_TRUE(segment);
    EXPECT_LE(std::abs(*segment), sm::kMaximumHeadingSegmentRad);
    current += *segment / 1.05858;
  }
  EXPECT_LT(std::abs(target - current), 0.10);
  EXPECT_EQ(phase.segments(), 4U);
  EXPECT_TRUE(phase.active());  // Only the Controller can verify actual arrival.
}

TEST(HeadingFeedback, OneDeadlineIncludesSegmentWaitsAndCannotRestartOnRetry)
{
  sm::HeadingFeedback phase;
  phase.begin(10, 45);
  ASSERT_TRUE(phase.next(11, 3, 0));
  EXPECT_THROW(phase.begin(20, 45), std::invalid_argument);
  EXPECT_DOUBLE_EQ(phase.remaining(54), 1.0);
  EXPECT_FALSE(phase.expired(54.999));
  EXPECT_TRUE(phase.expired(55));
  EXPECT_FALSE(phase.next(55, 3, 1));
  EXPECT_EQ(phase.segments(), 1U);
  EXPECT_TRUE(phase.expired(100));
}

TEST(HeadingFeedback, SignChangesAndRetriesCannotExceedEightTotalSegments)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45);
  for (std::size_t i = 0; i < sm::kMaximumHeadingSegments; ++i) {
    ASSERT_TRUE(phase.next(static_cast<double>(i), i % 2 ? -2 : 2, 0));
  }
  EXPECT_EQ(phase.segments(), 8U);
  EXPECT_FALSE(phase.next(9, 2, 0));
  EXPECT_FALSE(phase.expired(9));
  EXPECT_THROW(phase.begin(9, 45), std::invalid_argument);
}

TEST(HeadingFeedback, InvalidClockYawOrEmptyPhaseNeverProducesACommand)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  sm::HeadingFeedback phase;
  EXPECT_FALSE(phase.next(0, 1, 0));
  for (double wall : {nan, inf, -1.0}) {
    EXPECT_THROW(phase.begin(wall, 45), std::invalid_argument);
  }
  for (double timeout : {nan, inf, -1.0, 0.0, 45.0001}) {
    EXPECT_THROW(phase.begin(0, timeout), std::invalid_argument);
  }
  phase.begin(1, 45);
  for (double invalid : {nan, inf, -inf}) {
    EXPECT_FALSE(phase.next(2, invalid, 0));
    EXPECT_FALSE(phase.next(2, 1, invalid));
    EXPECT_FALSE(phase.next(invalid, 1, 0));
  }
  EXPECT_FALSE(phase.next(0, 1, 0));
  EXPECT_FALSE(phase.next(2, 0, 0));
  EXPECT_EQ(phase.segments(), 0U);
  EXPECT_TRUE(phase.expired(0));
}

TEST(HeadingFeedback, ClearingCompletedPhaseAllowsAnIndependentNewHeading)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45);
  ASSERT_TRUE(phase.next(1, 1, 0));
  phase.clear();
  EXPECT_FALSE(phase.active());
  EXPECT_EQ(phase.segments(), 0U);
  EXPECT_FALSE(phase.next(2, 1, 0));
  phase.begin(60, 45);
  EXPECT_DOUBLE_EQ(phase.remaining(60), 45.0);
  ASSERT_TRUE(phase.next(60, -1, 0));
  EXPECT_EQ(phase.segments(), 1U);
}

TEST(HeadingFeedback, ExistingShorterSpinTimeoutStillBoundsTheWholePhase)
{
  sm::HeadingFeedback phase;
  phase.begin(20, 5);
  ASSERT_TRUE(phase.next(21, 1, 0));
  EXPECT_TRUE(phase.expired(25));
  EXPECT_FALSE(phase.next(25, 1, 0));
}

TEST(HeadingFeedback, PositionCorrectionDoesNotSpendRemainingSpinAllowance)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45, 2, 245);
  ASSERT_TRUE(phase.next(1, 1, 0));
  ASSERT_TRUE(phase.pause_navigation(8.8));
  EXPECT_TRUE(phase.paused_for_navigation());
  EXPECT_FALSE(phase.next(20, 1, 0));
  ASSERT_TRUE(phase.resume_heading(38.914));
  EXPECT_NEAR(phase.remaining(38.914), 36.2, 1e-12);
  EXPECT_EQ(phase.segments(), 1U);
  ASSERT_TRUE(phase.next(40, 1, 0));
  EXPECT_EQ(phase.segments(), 2U);
  EXPECT_NEAR(phase.remaining(40), 35.114, 1e-12);
}

TEST(HeadingFeedback, ParameterRecursionIsIdempotentAndNavigationPausesAreBounded)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45, 2, 245);
  ASSERT_TRUE(phase.pause_navigation(1));
  ASSERT_TRUE(phase.pause_navigation(2));
  EXPECT_EQ(phase.navigation_pauses(), 1U);
  ASSERT_TRUE(phase.resume_heading(3));
  ASSERT_TRUE(phase.pause_navigation(4));
  EXPECT_EQ(phase.navigation_pauses(), 2U);
  ASSERT_TRUE(phase.resume_heading(5));
  EXPECT_FALSE(phase.pause_navigation(6));
  EXPECT_FALSE(phase.paused_for_navigation());
  EXPECT_EQ(phase.navigation_pauses(), 2U);
  ASSERT_TRUE(phase.next(6, 1, 0));
}

TEST(HeadingFeedback, StopAndRecoveryTimeIsChargedAfterNavigationTerminal)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45, 2, 245);
  ASSERT_TRUE(phase.pause_navigation(2));
  ASSERT_TRUE(phase.resume_heading(20));
  EXPECT_DOUBLE_EQ(phase.remaining(20), 43);
  EXPECT_DOUBLE_EQ(phase.remaining(30), 33);
  // A failed parameter request also returns to charged heading time.
  ASSERT_TRUE(phase.pause_navigation(31));
  ASSERT_TRUE(phase.resume_heading(32));
  EXPECT_DOUBLE_EQ(phase.remaining(42), 22);
  EXPECT_TRUE(phase.expired(64));
}

TEST(HeadingFeedback, Overall535SecondBoundStillExpiresDuringPausedNavigation)
{
  sm::HeadingFeedback phase;
  phase.begin(10, 45, 2, 245);
  EXPECT_DOUBLE_EQ(phase.overall_wall_limit(), 535);
  ASSERT_TRUE(phase.pause_navigation(11));
  EXPECT_FALSE(phase.expired(544.999));
  EXPECT_TRUE(phase.expired(545));
  EXPECT_FALSE(phase.resume_heading(545));
  EXPECT_FALSE(phase.next(545, 1, 0));
}

TEST(HeadingFeedback, PauseCannotResetSegmentsAndClockRewindsFailClosed)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45, 2, 245);
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(phase.next(i, 1, 0));
                                                                }
  ASSERT_TRUE(phase.pause_navigation(8));
  ASSERT_TRUE(phase.resume_heading(40));
  EXPECT_EQ(phase.segments(), 8U);
  EXPECT_FALSE(phase.next(40, 1, 0));
  ASSERT_TRUE(phase.pause_navigation(41));
  EXPECT_GT(phase.remaining(50), 0);
  EXPECT_FALSE(phase.resume_heading(49));
  EXPECT_TRUE(phase.expired(51));
}

TEST(HeadingFeedback, RejectsMalformedNavigationAllowancesAndUnconfiguredPauses)
{
  sm::HeadingFeedback phase;
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_THROW(phase.begin(0, 45, 4, 245), std::invalid_argument);
  EXPECT_THROW(phase.begin(0, 45, 1, 0), std::invalid_argument);
  EXPECT_THROW(phase.begin(0, 45, 1, -1), std::invalid_argument);
  EXPECT_THROW(phase.begin(0, 45, 1, inf), std::invalid_argument);
  EXPECT_THROW(phase.begin(0, 45, 2, std::numeric_limits<double>::max()), std::invalid_argument);
  phase.begin(0, 45);
  EXPECT_FALSE(phase.pause_navigation(1));
  EXPECT_EQ(phase.navigation_pauses(), 0U);
  EXPECT_FALSE(phase.paused_for_navigation());
}

TEST(HeadingFeedback, NonfinitePausedClockInvalidatesTheBudget)
{
  sm::HeadingFeedback phase;
  phase.begin(0, 45, 2, 245);
  ASSERT_TRUE(phase.pause_navigation(1));
  EXPECT_FALSE(phase.next(std::numeric_limits<double>::quiet_NaN(), 1, 0));
  EXPECT_FALSE(phase.resume_heading(2));
  EXPECT_TRUE(phase.expired(2));
}
