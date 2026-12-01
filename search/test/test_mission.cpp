// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "search/mission.hpp"

namespace sm = search_mission;

namespace
{
constexpr int64_t second = 1000000000LL;

sm::PoseSample pose(int64_t source_ns, double yaw = 0)
{
  return {2, 3, yaw, 0, 0, source_ns};
}

void advance(sm::ViewEvidence & view, int64_t from, int64_t to)
{
  for (auto stamp = from + 100000000LL; stamp < to; stamp += 100000000LL) {
    EXPECT_TRUE(view.update(stamp, pose(stamp)));
  }
  EXPECT_TRUE(view.update(to, pose(to)));
}

sm::CompletionEvidence successful_return()
{
  return {16, 16, true, true, true, 0.12, 0.04, 0.25, 0.10, 0, 0};
}
}  // namespace

TEST(MissionView, EmptyProcessedImagesCountAfterSettlingAndDwell)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  EXPECT_EQ(view.settled_after_ns(), 1500000000LL);
  // This path receives the processed array header, including an EMPTY array;
  // it neither inspects boxes nor creates person tracks.
  advance(view, second, 1800000000LL);
  EXPECT_FALSE(view.observe(1500000000LL, pose(1500000000LL), 1800000000LL));
  EXPECT_TRUE(view.observe(1600000000LL, pose(1600000000LL), 1800000000LL));
  advance(view, 1800000000LL, 2300000000LL);
  EXPECT_TRUE(view.observe(2100000000LL, pose(2100000000LL), 2300000000LL));
  EXPECT_EQ(view.images(), 2U);
  ASSERT_EQ(view.source_stamps().size(), 2U);
  EXPECT_EQ(view.source_stamps()[0], 1600000000LL);
  EXPECT_EQ(view.source_stamps()[1], 2100000000LL);
  advance(view, 2300000000LL, 3499999999LL);
  EXPECT_FALSE(view.complete(3499999999LL));
  ASSERT_TRUE(view.update(3500000000LL, pose(3500000000LL)));
  EXPECT_TRUE(view.complete(3500000000LL));
}

TEST(MissionView, DuplicateOldAndTransitImagesNeverEarnCredit)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 3 * second);
  EXPECT_FALSE(view.observe(second, pose(second), 3 * second));
  EXPECT_TRUE(view.observe(2 * second, pose(2 * second), 3 * second));
  EXPECT_FALSE(view.observe(2 * second, pose(2 * second), 3 * second));
  EXPECT_FALSE(view.observe(1800000000LL, pose(1800000000LL), 3 * second));
  EXPECT_EQ(view.images(), 1U);
  EXPECT_FALSE(view.complete(20 * second));
}

TEST(MissionView, MovementInvalidatesSettlingAndPreviouslyCollectedEvidence)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 2200000000LL);
  EXPECT_TRUE(view.observe(2 * second, pose(2 * second), 2200000000LL));
  advance(view, 2200000000LL, 2900000000LL);
  auto moving = pose(3 * second);
  moving.angular_speed = -0.031;
  EXPECT_FALSE(view.update(3 * second, moving));
  EXPECT_EQ(view.images(), 0U);
  EXPECT_EQ(view.stationary_since_ns(), 0);
  ASSERT_TRUE(view.update(4 * second, pose(4 * second)));
  EXPECT_EQ(view.settled_after_ns(), 4500000000LL);
  advance(view, 4 * second, 5200000000LL);
  EXPECT_FALSE(view.observe(3 * second, pose(3 * second), 5200000000LL));
  EXPECT_TRUE(view.observe(5 * second, pose(5 * second), 5200000000LL));
  advance(view, 5200000000LL, 5700000000LL);
  EXPECT_TRUE(view.observe(5500000000LL, pose(5500000000LL), 5700000000LL));
  advance(view, 5700000000LL, 6499999999LL);
  EXPECT_FALSE(view.complete(6499999999LL));
  ASSERT_TRUE(view.update(6500000000LL, pose(6500000000LL)));
  EXPECT_TRUE(view.complete(6500000000LL));
}

TEST(MissionView, HistoricalMovingOrWrongHeadingPoseCannotUseLaterArrivalPose)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 3 * second);
  auto historical = pose(2 * second, 0.20);
  EXPECT_FALSE(view.observe(2 * second, historical, 3 * second));
  EXPECT_EQ(view.last_reason(), "image_heading_gate");
  EXPECT_EQ(view.images(), 0U);
  EXPECT_FALSE(view.complete(20 * second));
  ASSERT_TRUE(view.update(4 * second, pose(4 * second)));
  advance(view, 4 * second, 5200000000LL);
  historical = pose(5 * second);
  historical.linear_speed = 0.021;
  EXPECT_FALSE(view.observe(5 * second, historical, 5200000000LL));
  EXPECT_EQ(view.last_reason(), "image_moving");
  EXPECT_EQ(view.stationary_since_ns(), 0);
}

TEST(MissionView, TightPositionToleranceAndWrappedYawAreApplied)
{
  constexpr double pi = 3.14159265358979323846;
  sm::ViewEvidence view;
  view.begin({2, 3, pi - 0.02, 0.05}, second);
  auto actual = pose(second, -pi + 0.02);
  actual.x += 0.049;
  EXPECT_TRUE(view.update(second, actual));
  for (auto stamp = 1100000000LL; stamp < 2 * second; stamp += 100000000LL) {
    actual.source_ns = stamp;
    EXPECT_TRUE(view.update(stamp, actual));
  }
  actual.source_ns = 2 * second;
  actual.x += 0.002;
  EXPECT_FALSE(view.update(2 * second, actual));
  EXPECT_EQ(view.last_reason(), "position_gate");
  actual = pose(3 * second, -pi + 0.16);
  EXPECT_FALSE(view.update(3 * second, actual));
  EXPECT_EQ(view.last_reason(), "heading_gate");
}

TEST(MissionView, StaleFutureMalformedAndWrongTimestampImagesAreRejected)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 4 * second);
  EXPECT_FALSE(view.observe(0, pose(0), 2 * second));
  EXPECT_FALSE(view.observe(2 * second, pose(3 * second), 4 * second));
  EXPECT_FALSE(view.observe(2 * second, pose(2 * second), 7000000001LL));
  EXPECT_FALSE(view.observe(5 * second, pose(5 * second), 4 * second));
  auto malformed = pose(2 * second);
  malformed.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(view.observe(2 * second, malformed, 4 * second));
  EXPECT_EQ(view.images(), 0U);
  EXPECT_FALSE(view.complete(100 * second));
}

TEST(MissionView, ClockRewindAndNewHeadingResetPreviousEvidence)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 4 * second);
  ASSERT_TRUE(view.observe(2 * second, pose(2 * second), 4 * second));
  ASSERT_TRUE(view.observe(3 * second, pose(3 * second), 4 * second));
  ASSERT_TRUE(view.complete(4 * second));
  EXPECT_FALSE(view.update(2 * second, pose(2 * second)));
  EXPECT_EQ(view.images(), 0U);
  EXPECT_FALSE(view.complete(4 * second));
  view.begin({2, 3, 1.0}, 5 * second);
  EXPECT_FALSE(view.observe(3 * second, pose(3 * second), 5 * second));
  EXPECT_EQ(view.images(), 0U);
}

TEST(MissionView, MissingImagesCannotCompleteEvenAfterArbitraryDwell)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  EXPECT_FALSE(view.complete(1000 * second));
  ASSERT_TRUE(view.update(second, pose(second)));
  advance(view, second, 1000 * second);
  EXPECT_FALSE(view.complete(1000 * second));
  EXPECT_TRUE(view.observe(999 * second, pose(999 * second), 1000 * second));
  EXPECT_FALSE(view.complete(1000 * second));
}

TEST(MissionView, RejectsInvalidPolicyTargetsAndCurrentPose)
{
  sm::ViewPolicy policy;
  policy.minimum_images = 1;
  EXPECT_THROW(sm::ViewEvidence invalid(policy), std::invalid_argument);
  policy = {};
  policy.dwell_ns = 0;
  EXPECT_THROW(sm::ViewEvidence invalid(policy), std::invalid_argument);
  policy = {};
  policy.max_linear_speed_mps = std::numeric_limits<double>::infinity();
  EXPECT_THROW(sm::ViewEvidence invalid(policy), std::invalid_argument);
  sm::ViewEvidence view;
  EXPECT_THROW(view.begin({2, 3, 0, 0}, second), std::invalid_argument);
  EXPECT_THROW(view.begin({2, 3, 0}, 0), std::invalid_argument);
  EXPECT_FALSE(view.update(second, pose(second)));
  view.begin({2, 3, 0}, second);
  auto malformed = pose(second);
  malformed.linear_speed = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(view.update(second, malformed));
  EXPECT_FALSE(view.update(second, pose(2 * second)));
}

TEST(MissionView, StaleCurrentPoseAndMissingUpdateContinuityResetTheView)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, second);
  ASSERT_TRUE(view.update(second, pose(second)));
  EXPECT_FALSE(view.update(1300000001LL, pose(second)));
  EXPECT_EQ(view.last_reason(), "current_pose_time");
  ASSERT_TRUE(view.update(2 * second, pose(2 * second)));
  advance(view, 2 * second, 3 * second);
  EXPECT_TRUE(view.observe(2700000000LL, pose(2700000000LL), 3 * second));
  EXPECT_FALSE(view.update(3600000000LL, pose(3600000000LL)));
  EXPECT_EQ(view.last_reason(), "pose_update_gap");
  EXPECT_EQ(view.images(), 0U);
  ASSERT_TRUE(view.update(4 * second, pose(4 * second)));
  advance(view, 4 * second, 5 * second);
  EXPECT_FALSE(view.observe(4800000000LL, pose(4800000000LL), 5400000000LL));
  EXPECT_EQ(view.last_reason(), "current_pose_not_fresh");
  EXPECT_FALSE(view.complete(10 * second));
}

TEST(MissionView, FreshLaggedPoseMustCoverTheEntireDwellInSourceTime)
{
  sm::ViewEvidence view;
  view.begin({2, 3, 0}, 500000000LL);
  ASSERT_TRUE(view.update(second, pose(750000000LL)));
  EXPECT_EQ(view.settled_after_ns(), 1500000000LL);
  // Each pose is fresh under the existing 300 ms limit, but 250 ms behind
  // arrival time. A completed ROS clock interval cannot fill that missing
  // stationary evidence at the end of the required dwell.
  for (auto now = 1100000000LL; now <= 3500000000LL; now += 100000000LL) {
    ASSERT_TRUE(view.update(now, pose(now - 250000000LL)));
    if (now == 2200000000LL) {
      ASSERT_TRUE(view.observe(2 * second, pose(2 * second), now));
    }
    if (now == 2700000000LL) {
      ASSERT_TRUE(view.observe(2500000000LL, pose(2500000000LL), now));
    }
  }
  EXPECT_EQ(view.images(), 2U);
  EXPECT_EQ(view.stationary_through_ns(), 3250000000LL);
  EXPECT_FALSE(view.complete(3500000000LL));
  ASSERT_TRUE(view.update(3750000000LL, pose(3500000000LL)));
  EXPECT_EQ(view.stationary_through_ns(), 3500000000LL);
  EXPECT_TRUE(view.complete(3750000000LL));
  view.invalidate("movement");
  EXPECT_EQ(view.stationary_through_ns(), 0);
  EXPECT_FALSE(view.complete(4 * second));
}

TEST(MissionAction, AllFailureOutcomesAreBoundedAndNeverAdvance)
{
  for (auto outcome : {sm::ActionOutcome::Rejected, sm::ActionOutcome::Aborted,
      sm::ActionOutcome::TimedOut, sm::ActionOutcome::Unavailable})
  {
    sm::AttemptBudget budget(2);
    EXPECT_EQ(budget.finish(outcome), sm::AttemptDecision::Retry);
    EXPECT_EQ(budget.finish(outcome), sm::AttemptDecision::Fail);
    EXPECT_EQ(budget.attempts(), 2U);
    EXPECT_EQ(budget.finish(sm::ActionOutcome::Succeeded), sm::AttemptDecision::Fail);
  }
}

TEST(MissionAction, CancellationIsTerminalAndOnlySuccessAdvances)
{
  sm::AttemptBudget budget(2);
  EXPECT_EQ(budget.finish(sm::ActionOutcome::Canceled), sm::AttemptDecision::Fail);
  EXPECT_EQ(budget.finish(sm::ActionOutcome::Succeeded), sm::AttemptDecision::Fail);
  budget.reset();
  EXPECT_EQ(budget.finish(sm::ActionOutcome::Aborted), sm::AttemptDecision::Retry);
  EXPECT_EQ(budget.finish(sm::ActionOutcome::Succeeded), sm::AttemptDecision::Advance);
  EXPECT_THROW(sm::AttemptBudget invalid(0), std::invalid_argument);
}

TEST(MissionCompletion, RequiresEveryViewAndDoesNotDependOnAnyPersonCount)
{
  auto evidence = successful_return();
  std::string reason;
  EXPECT_TRUE(sm::can_complete(evidence, &reason));
  EXPECT_TRUE(reason.empty());
  evidence.views_completed = 15;
  EXPECT_FALSE(sm::can_complete(evidence, &reason));
  EXPECT_EQ(reason, "required_views_incomplete");
  evidence.views_completed = 17;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence.views_required = evidence.views_completed = 0;
  EXPECT_FALSE(sm::can_complete(evidence));
}

TEST(MissionCompletion, FailedHomeActionCannotPassEvenAtPerfectHomeCoordinates)
{
  auto evidence = successful_return();
  evidence.home_action_succeeded = false;
  evidence.home_xy_error_m = evidence.home_yaw_error_rad = 0;
  std::string reason;
  EXPECT_FALSE(sm::can_complete(evidence, &reason));
  EXPECT_EQ(reason, "home_action_not_succeeded");
}

TEST(MissionCompletion, RequiresRecordedHomeAndCompatibleLocalizationEpoch)
{
  auto evidence = successful_return();
  evidence.home_recorded = false;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.localization_epoch_valid = false;
  std::string reason;
  EXPECT_FALSE(sm::can_complete(evidence, &reason));
  EXPECT_EQ(reason, "home_epoch_invalid");
}

TEST(MissionCompletion, AppliesInclusiveAchievedReturnAndStationaryBoundaries)
{
  auto evidence = successful_return();
  evidence.home_xy_error_m = 0.25;
  evidence.home_yaw_error_rad = 0.10;
  evidence.linear_speed_mps = 0.02;
  evidence.angular_speed_rps = -0.03;
  EXPECT_TRUE(sm::can_complete(evidence));
  evidence.home_xy_error_m += 0.000001;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence.home_xy_error_m = 0.25;
  evidence.home_yaw_error_rad += 0.000001;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.linear_speed_mps = 0.020001;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.angular_speed_rps = -0.030001;
  EXPECT_FALSE(sm::can_complete(evidence));
}

TEST(MissionCompletion, RejectsUnknownNonfiniteAndNegativeReturnMeasurements)
{
  EXPECT_FALSE(sm::can_complete(sm::CompletionEvidence{}));
  for (auto member : {&sm::CompletionEvidence::home_xy_error_m,
      &sm::CompletionEvidence::home_yaw_error_rad,
      &sm::CompletionEvidence::linear_speed_mps,
      &sm::CompletionEvidence::angular_speed_rps})
  {
    auto evidence = successful_return();
    evidence.*member = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(sm::can_complete(evidence));
    evidence.*member = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(sm::can_complete(evidence));
  }
  auto evidence = successful_return();
  evidence.home_xy_error_m = -1;
  EXPECT_FALSE(sm::can_complete(evidence));
}

TEST(MissionCompletion, HonorsTighterConfiguredGatesAndRejectsLooserOnes)
{
  auto evidence = successful_return();
  evidence.home_xy_tolerance_m = 0.10;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.home_yaw_tolerance_rad = 0.03;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.home_xy_tolerance_m = 0.250001;
  EXPECT_FALSE(sm::can_complete(evidence));
  evidence = successful_return();
  evidence.home_yaw_tolerance_rad = 0.100001;
  EXPECT_FALSE(sm::can_complete(evidence));
}
