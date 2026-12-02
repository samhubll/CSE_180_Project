// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <cerrno>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#include "gtest/gtest.h"
#include "search/mission.hpp"

namespace sm = search_mission;

TEST(MissionWorker, ChildClosesInheritedDescriptorsAndPreservesParentAndStandardStreams)
{
  int channels[2];
  ASSERT_EQ(pipe(channels), 0);
  const int high_fd = fcntl(channels[0], F_DUPFD, 1024);
  ASSERT_GE(high_fd, 1024);
  int standard_flags[3];
  for (int fd = 0; fd < 3; ++fd) {
    standard_flags[fd] = fcntl(fd, F_GETFD);
                                                                          }
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    // Use only descriptor syscalls and _exit after fork; no gtest callbacks.
    bool valid = sm::close_inherited_descriptors();
    for (int fd : {channels[0], channels[1], high_fd}) {
      errno = 0;
      valid = valid && fcntl(fd, F_GETFD) == -1 && errno == EBADF;
    }
    for (int fd = 0; fd < 3; ++fd) {
      valid = valid && fcntl(fd, F_GETFD) == standard_flags[fd];
    }
    _exit(valid ? 0 : 1);
  }
  int status = 0;
  pid_t reaped;
  do {
    reaped = waitpid(child, &status, 0);
                                          } while (reaped == -1 && errno == EINTR);
  EXPECT_EQ(reaped, child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_GE(fcntl(high_fd, F_GETFD), 0);
  const char sent = 'x';
  ASSERT_EQ(write(channels[1], &sent, 1), 1);
  char received = 0;
  ASSERT_EQ(read(channels[0], &received, 1), 1);
  EXPECT_EQ(received, sent);
  close(high_fd);
  close(channels[0]);
  close(channels[1]);
}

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

std::array<double, 36> covariance(double x, double y, double yaw)
{
  std::array<double, 36> result{};
  result[0] = x; result[7] = y; result[35] = yaw;
  return result;
}
}  // namespace

TEST(MissionLocalization, RotationAboutCurrentBaseDoesNotInventATranslationJump)
{
  const double odom_x = 50, odom_y = -30, correction_yaw = 0.04;
  const sm::FrameTransform2D before{0, 0, 0};
  const sm::FrameTransform2D after{
    odom_x - std::cos(correction_yaw) * odom_x + std::sin(correction_yaw) * odom_y,
    odom_y - std::sin(correction_yaw) * odom_x - std::cos(correction_yaw) * odom_y,
    correction_yaw};
  ASSERT_GT(std::hypot(after.x - before.x, after.y - before.y), 0.5);
  const auto correction = sm::map_correction_delta(before, after, odom_x, odom_y);
  EXPECT_NEAR(correction.translation_m, 0, 1e-12);
  EXPECT_NEAR(correction.yaw_rad, correction_yaw, 1e-12);
  sm::RecoveryWindow window;
  window.begin(0, second, before.x, before.y, before.yaw);
  EXPECT_FALSE(window.cumulative_jump(after.x, after.y, after.yaw, odom_x, odom_y));
}

TEST(MissionLocalization, CorrectionIsInvariantToTranslatedAndRotatedOdomCoordinates)
{
  const sm::FrameTransform2D before{1.2, -3.4, 0.15};
  const sm::FrameTransform2D after{1.3, -3.35, 0.18};
  const double odom_x = 4, odom_y = 2.7;
  const auto original = sm::map_correction_delta(before, after, odom_x, odom_y);
  // Define old odom coordinates = R(phi) * new coordinates + shift. Compose
  // both transforms with that same change of coordinates and re-express base.
  const double shift_x = 100, shift_y = -80, phi = 0.7;
  const auto rebase = [shift_x, shift_y, phi](const sm::FrameTransform2D & frame) {
      return sm::FrameTransform2D{
      frame.x + std::cos(frame.yaw) * shift_x - std::sin(frame.yaw) * shift_y,
      frame.y + std::sin(frame.yaw) * shift_x + std::cos(frame.yaw) * shift_y,
      frame.yaw + phi};
    };
  const auto rebased_before = rebase(before), rebased_after = rebase(after);
  const double rebased_x = std::cos(phi) * (odom_x - shift_x) +
    std::sin(phi) * (odom_y - shift_y);
  const double rebased_y = -std::sin(phi) * (odom_x - shift_x) +
    std::cos(phi) * (odom_y - shift_y);
  const auto rebased = sm::map_correction_delta(
    rebased_before, rebased_after, rebased_x, rebased_y);
  EXPECT_NEAR(rebased.translation_m, original.translation_m, 1e-12);
  EXPECT_NEAR(rebased.yaw_rad, original.yaw_rad, 1e-12);
  EXPECT_LT(original.translation_m, 0.5);
  EXPECT_GT(std::hypot(rebased_after.x - rebased_before.x,
      rebased_after.y - rebased_before.y), 0.5);
}

TEST(MissionLocalization, ActualLargeBaseCorrectionAndYawJumpStillFailClosed)
{
  const auto translated = sm::map_correction_delta({0, 0, 0}, {0.6, 0, 0}, 4, 2.7);
  EXPECT_NEAR(translated.translation_m, 0.6, 1e-12);
  EXPECT_DOUBLE_EQ(translated.yaw_rad, 0);
  sm::RecoveryWindow window;
  window.begin(0, second, 0, 0, 0);
  EXPECT_TRUE(window.cumulative_jump(0.6, 0, 0, 4, 2.7));
  // Conversely, a rotation can displace base by >0.5 m with no raw translation.
  const auto rotated = sm::map_correction_delta({0, 0, 0}, {0, 0, 0.04}, 20, 0);
  EXPECT_GT(rotated.translation_m, 0.5);
  EXPECT_TRUE(window.cumulative_jump(0, 0, 0.04, 20, 0));
  EXPECT_TRUE(window.cumulative_jump(0, 0, 0.35001, 0, 0));
  const double pi = 3.14159265358979323846;
  const auto wrapped = sm::map_correction_delta({0, 0, pi - 0.01},
      {0, 0, -pi + 0.01}, 0, 0);
  EXPECT_NEAR(wrapped.yaw_rad, 0.02, 1e-12);
}

TEST(MissionLocalization, InvalidTransformBaseAndOverflowReturnUnboundedCorrection)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < 8; ++index) {
    for (double invalid : {nan, inf, -inf}) {
      std::array<double, 8> values{};
      values[index] = invalid;
      const auto correction = sm::map_correction_delta(
        {values[0], values[1], values[2]}, {values[3], values[4], values[5]},
        values[6], values[7]);
      EXPECT_TRUE(std::isinf(correction.translation_m));
      EXPECT_TRUE(std::isinf(correction.yaw_rad));
    }
  }
  const double maximum = std::numeric_limits<double>::max();
  const auto overflow = sm::map_correction_delta({-maximum, 0, 0}, {maximum, 0, 0}, 0, 0);
  EXPECT_TRUE(std::isinf(overflow.translation_m));
  EXPECT_TRUE(std::isinf(overflow.yaw_rad));
  sm::RecoveryWindow window;
  window.begin(0, second, 0, 0, 0);
  EXPECT_TRUE(window.cumulative_jump(0, 0, 0, nan, 0));
  EXPECT_TRUE(window.cumulative_jump(0, 0, 0, 0, inf));
}

TEST(MissionNavigation, InnerGoalsReserveRoomWithinOrdinaryTightAndPocketGates)
{
  EXPECT_DOUBLE_EQ(sm::kPositionOnlyNavigationYawToleranceRad, 3.2);
  const double pi = 3.14159265358979323846;
  EXPECT_GT(sm::kPositionOnlyNavigationYawToleranceRad, pi);
  for (const auto & sample : {std::array<double, 2>{0.25, 0.10}, {0.05, 0.020},
      {0.03, 0.012}})
  {
    const auto policy = sm::navigation_goal_policy(sample[0]);
    EXPECT_NEAR(policy.xy_tolerance_m, sample[1], 1e-12);
    EXPECT_NEAR(policy.progress_radius_m, sample[1], 1e-12);
    EXPECT_LT(policy.xy_tolerance_m, sample[0]);
    EXPECT_DOUBLE_EQ(policy.yaw_tolerance_rad, sm::kPositionOnlyNavigationYawToleranceRad);
    EXPECT_FALSE(policy.stateful);
    for (const double heading : {-4 * pi, -pi, -2.384342, 0.0, 2.384342, pi, 4 * pi}) {
      EXPECT_LT(sm::angle_error(heading, 0), policy.yaw_tolerance_rad);
    }
  }
  const auto home = sm::navigation_goal_policy(0.25);
  EXPECT_DOUBLE_EQ(home.yaw_tolerance_rad, sm::kPositionOnlyNavigationYawToleranceRad);
  EXPECT_NEAR(home.xy_tolerance_m, 0.10, 1e-12);
}

TEST(MissionNavigation, PositionOnlyNavigationDoesNotScoreFinalHeading)
{
  for (double outer_gate : {0.25, 0.05, 0.03}) {
    const auto policy = sm::navigation_goal_policy(outer_gate);
    EXPECT_FALSE(policy.goal_angle_enabled);
    EXPECT_FALSE(policy.stateful);
    EXPECT_DOUBLE_EQ(policy.yaw_tolerance_rad, sm::kPositionOnlyNavigationYawToleranceRad);
    EXPECT_DOUBLE_EQ(policy.goal_angle_activation_m, policy.path_angle_deactivation_m);
    EXPECT_DOUBLE_EQ(policy.goal_angle_activation_m, policy.xy_tolerance_m);
    EXPECT_DOUBLE_EQ(policy.progress_radius_m, policy.xy_tolerance_m);
    EXPECT_LT(policy.xy_tolerance_m, outer_gate);
  }
}

TEST(MissionNavigation, RetryAdmitsTheObservedStoppedWindowButPreservesStrictViewCredit)
{
  const auto first = sm::navigation_goal_policy(0.05);
  const auto retry = sm::navigation_goal_policy(0.05, true);
  // North03 had a 4.068 sim-second stopped window with these radial bounds.
  // This checks policy feasibility, not counterfactual controller success.
  constexpr double observed_minimum = 0.032663;
  constexpr double observed_maximum = 0.037688;
  EXPECT_GT(observed_minimum, first.xy_tolerance_m);
  EXPECT_LT(observed_maximum, retry.xy_tolerance_m);
  EXPECT_LT(retry.xy_tolerance_m, 0.05);
  EXPECT_DOUBLE_EQ(retry.progress_radius_m, retry.xy_tolerance_m);
  EXPECT_DOUBLE_EQ(retry.goal_angle_activation_m, retry.path_angle_deactivation_m);
  EXPECT_DOUBLE_EQ(sm::navigation_goal_policy(0.25, true).xy_tolerance_m, 0.10);

  sm::ViewEvidence view;
  view.begin({2, 3, 0, 0.05}, second);
  auto actual = pose(second);
  actual.x += observed_maximum;
  for (auto stamp = second; stamp <= 2 * second; stamp += 100000000LL) {
    actual.source_ns = stamp;
    ASSERT_TRUE(view.update(stamp, actual));
  }
  actual.source_ns = 1600000000LL;
  ASSERT_TRUE(view.observe(actual.source_ns, actual, 2 * second));
  actual.source_ns = 1800000000LL;
  ASSERT_TRUE(view.observe(actual.source_ns, actual, 2 * second));
  ASSERT_EQ(view.images(), 2U);
  EXPECT_FALSE(view.complete(2 * second));

  // The earlier measured radial drift remains a risk for the wider retry.
  // It must erase credit, rather than turn a successful Navigate into a scan.
  actual.source_ns = 2100000000LL;
  actual.x += 0.05006503074488753 - 0.03431188918699901;
  ASSERT_FALSE(view.update(actual.source_ns, actual));
  EXPECT_EQ(view.last_reason(), "position_gate");
  EXPECT_EQ(view.images(), 0U);
  EXPECT_FALSE(view.complete(actual.source_ns));
}

TEST(MissionNavigation, ObservedLateXYDriftNoLongerStartsAtTheInnerGoalBoundary)
{
  const auto policy = sm::navigation_goal_policy(0.05);
  // Smoke10's successful corrective arrival later crossed the mission gate.
  // This replays its radial increase, not a bound on future localization error.
  const double arrival_error = 0.03431188918699901;
  const double later_error = 0.05006503074488753;
  const double observed_radial_increase = later_error - arrival_error;
  EXPECT_GT(arrival_error, policy.xy_tolerance_m);
  EXPECT_GT(later_error, 0.05);
  EXPECT_LT(policy.xy_tolerance_m + observed_radial_increase, 0.05);
  // A representative approach from the observed first correction trigger to
  // the new inner goal makes measurable progress, unlike the old 0.5 m radius.
  const double correction_distance = 0.0509514785742479 - policy.xy_tolerance_m;
  EXPECT_GT(correction_distance, policy.progress_radius_m);
  EXPECT_LT(correction_distance, 0.5);
}

TEST(MissionNavigation, HistoricalCriticDomainsRemainInsidePositionOnlyInnerGoal)
{
  const auto tight = sm::navigation_goal_policy(0.05);
  // Fresh laser-profile trial02's post-spin correction was 0.21625 m from
  // target with only 0.08049 rad yaw error, then Navigate aborted. This checks
  // the critic's activation condition, not a simulated MPPI convergence proof.
  const double observed_distance = 0.21625033709560257;
  EXPECT_LT(observed_distance, 0.5);  // Course final-yaw scoring was active.
  EXPECT_GT(observed_distance, tight.goal_angle_activation_m);
  EXPECT_LT(0.010, tight.goal_angle_activation_m);
  // The same inner distance rule applies to home. Heading acceptance now
  // belongs to the separate alignment step, not this position-only action.
  const auto home = sm::navigation_goal_policy(0.25);
  EXPECT_DOUBLE_EQ(home.goal_angle_activation_m, home.xy_tolerance_m);
  EXPECT_GT(home.goal_angle_activation_m, tight.goal_angle_activation_m);
  EXPECT_LT(0.08, home.goal_angle_activation_m);
}

TEST(MissionNavigation, RejectsInvalidPositionInputsAndKeepsFixedNavigationYawAllowance)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double value : {0.0, -0.01, nan, inf, -inf}) {
    EXPECT_THROW(sm::navigation_goal_policy(value), std::invalid_argument);
    EXPECT_THROW(sm::navigation_goal_policy(value, true), std::invalid_argument);
  }
  EXPECT_THROW(sm::navigation_goal_policy(
      std::numeric_limits<double>::denorm_min()), std::invalid_argument);
  EXPECT_THROW(sm::navigation_goal_policy(
      std::numeric_limits<double>::denorm_min(), true), std::invalid_argument);
  const auto small = sm::navigation_goal_policy(0.01);
  EXPECT_GT(small.xy_tolerance_m, 0);
  EXPECT_DOUBLE_EQ(small.yaw_tolerance_rad, sm::kPositionOnlyNavigationYawToleranceRad);
  const auto capped = sm::navigation_goal_policy(std::numeric_limits<double>::max());
  EXPECT_DOUBLE_EQ(capped.xy_tolerance_m, 0.10);
  EXPECT_DOUBLE_EQ(capped.progress_radius_m, 0.10);
}

TEST(MissionNavigation, PositionHeadingRemainsAvailableAtTheObservedHover)
{
  const auto policy = sm::navigation_goal_policy(0.05);
  // Motion01's diagnostic TF samples: position was outside both possible
  // 2/3 cm inner goals, with the target almost perpendicular to the base.
  const double distance = std::hypot(3.875 - 3.947, -15.655 + 15.528);
  const double bearing = std::atan2(-15.655 + 15.528, 3.875 - 3.947);
  const double bearing_error = sm::angle_error(bearing, -0.403);
  EXPECT_NEAR(distance, 0.146, 0.001);
  EXPECT_GT(bearing_error, 1.0);  // Unchanged course PathAngle bearing limit.
  EXPECT_GT(distance, 0.03);     // Relaxing only the inner XY cannot fix this.
  EXPECT_LT(distance, 0.5);      // Old PathAngle threshold removed guidance.
  EXPECT_GT(distance, policy.path_angle_deactivation_m);
  EXPECT_GT(distance, policy.goal_angle_activation_m);
  for (const double outer_gate : {0.25, 0.05, 0.03}) {
    const auto item = sm::navigation_goal_policy(outer_gate);
    EXPECT_DOUBLE_EQ(item.path_angle_deactivation_m, item.goal_angle_activation_m);
    EXPECT_DOUBLE_EQ(item.path_angle_deactivation_m, item.xy_tolerance_m);
  }
  // This verifies the two distance domains, not rollout convergence or drift.
  EXPECT_LT(0.010, policy.goal_angle_activation_m);
}

TEST(MissionAmcl, PreservesReadinessLimitsAndNumericalCovarianceTolerance)
{
  EXPECT_EQ(sm::assess_amcl(true, covariance(0.25, 0.25, 0.12)).health,
    sm::AmclHealth::Healthy);
  auto roundoff = covariance(-3e-11, 0.05, 0.02);
  roundoff[1] = -0.03;  // Covariances may have negative off-diagonal entries.
  EXPECT_EQ(sm::assess_amcl(true, roundoff).health, sm::AmclHealth::Healthy);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0.02, 0.2572487, 0.02)).health,
    sm::AmclHealth::Recoverable);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0.02, 0.2502003, 0.02)).health,
    sm::AmclHealth::Recoverable);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0.02, 0.2475403, 0.02)).health,
    sm::AmclHealth::Healthy);
}

TEST(MissionAmcl, RecoveryEligibilityNeverMeansHealthy)
{
  EXPECT_EQ(sm::assess_amcl(true, covariance(1, 1, 0.48)).health,
    sm::AmclHealth::Recoverable);
  for (const auto & bad : {covariance(1.0001, 0.1, 0.1), covariance(0.1, 1.0001, 0.1),
      covariance(0.1, 0.1, 0.4801), covariance(100, 100, 100)})
  {
    EXPECT_EQ(sm::assess_amcl(true, bad).health, sm::AmclHealth::Fatal);
  }
}

TEST(MissionAmcl, RejectsMalformedUnboundedAndNonfiniteInputs)
{
  EXPECT_EQ(sm::assess_amcl(false, covariance(0, 0, 0)).health, sm::AmclHealth::Fatal);
  for (std::size_t index = 0; index < 36; ++index) {
    auto bad = covariance(0, 0, 0);
    bad[index] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(sm::assess_amcl(true, bad).health, sm::AmclHealth::Fatal) << index;
    bad[index] = std::numeric_limits<double>::infinity();
    EXPECT_EQ(sm::assess_amcl(true, bad).health, sm::AmclHealth::Fatal) << index;
  }
  for (std::size_t index : {0U, 7U, 35U}) {
    auto bad = covariance(0, 0, 0);
    bad[index] = -1e-6;
    EXPECT_EQ(sm::assess_amcl(true, bad).health, sm::AmclHealth::Fatal);
  }
  EXPECT_EQ(sm::assess_amcl(true, covariance(0.2, 0.2, 0.1), 0.1, 0.05).health,
    sm::AmclHealth::Recoverable);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0, 0, 0), 0.26).health,
    sm::AmclHealth::Fatal);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0, 0, 0), 0.25, 0.13).health,
    sm::AmclHealth::Fatal);
  EXPECT_EQ(sm::assess_amcl(true, covariance(0, 0, 0), 0).health, sm::AmclHealth::Fatal);
}

TEST(MissionScan, ModerateObservedResidualsAllowRecoveryButNeverEarnReadiness)
{
  EXPECT_EQ(sm::assess_scan_quality(true, 97, second, 2 * second, 0.09, 0.5999999).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, 3 * second, 0.20, 0.50).health,
    sm::ScanHealth::Healthy);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.50, 1.0).health,
    sm::ScanHealth::Recoverable);
  // Actual first-full-run failure: healthy majority with a large endpoint tail.
  EXPECT_EQ(sm::assess_scan_quality(true, 92, second, second, 0.06, 1.440365767).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.50, 3.0).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.20001, 0.50).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.20, 0.50001).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.50001, 1.0).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.50,
      std::nextafter(3.0, std::numeric_limits<double>::infinity())).health,
    sm::ScanHealth::Fatal);
}

TEST(MissionScan, RejectsMissingStaleFutureAndUnsupportedSources)
{
  EXPECT_EQ(sm::assess_scan_quality(true, 40, 0, second, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, 0, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second + 1, second, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, 3 * second + 1, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(false, 100, second, second, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 39, second, second, 0.1, 0.2).health,
    sm::ScanHealth::Fatal);
}

TEST(MissionScan, RejectsMalformedResidualsAndCannotLoosenAcceptance)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & pair : {std::array<double, 2>{nan, 0.2}, {0.1, nan},
      {inf, inf}, {-0.01, 0.2}, {0.1, -0.01}, {0.3, 0.2}})
  {
    EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, pair[0], pair[1]).health,
      sm::ScanHealth::Fatal);
  }
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.1, 0.2, 0.05, 0.1).health,
    sm::ScanHealth::Recoverable);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.1, 0.2, 0.21).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.1, 0.2, 0.2, 0.51).health,
    sm::ScanHealth::Fatal);
  EXPECT_EQ(sm::assess_scan_quality(true, 40, second, second, 0.1, 0.2, 0).health,
    sm::ScanHealth::Fatal);
}

TEST(MissionRecovery, ObservationFenceRejectsUncertainDelayedAndInvalidSourceImages)
{
  sm::ObservationFence fence;
  EXPECT_TRUE(fence.paused());
  EXPECT_FALSE(fence.accepts(second));
  EXPECT_THROW(fence.start(0), std::invalid_argument);
  fence.start(second);
  EXPECT_TRUE(fence.accepts(second));
  EXPECT_FALSE(fence.accepts(second - 1));
  EXPECT_FALSE(fence.accepts(0));
  fence.pause();
  EXPECT_FALSE(fence.accepts(3 * second));
  fence.resume(4 * second);
  EXPECT_FALSE(fence.accepts(3 * second));
  EXPECT_TRUE(fence.accepts(4 * second));
  fence.resume(2 * second);
  EXPECT_EQ(fence.cutoff_ns(), 4 * second);
  EXPECT_FALSE(fence.accepts(3 * second));
  EXPECT_THROW(fence.resume(-1), std::invalid_argument);
}

TEST(MissionRecovery, RequiresThreeIncreasingHealthyUpdatesSpanningOneSourceSecond)
{
  sm::RecoveryWindow window;
  EXPECT_FALSE(window.healthy_ready());
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, second));
  window.begin(20, second, 0, 0, 0);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, second));
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 2 * second));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 2 * second));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, second + 1));
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 2400000000LL));
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 2900000000LL));
  EXPECT_EQ(window.healthy_count(), 3U);
  EXPECT_FALSE(window.healthy_ready());
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 3 * second));
  EXPECT_TRUE(window.healthy_ready());
  EXPECT_EQ(window.first_healthy_source_ns(), 2 * second);
  EXPECT_EQ(window.last_healthy_source_ns(), 3 * second);
}

TEST(MissionRecovery, NewUnhealthyUpdateResetsStableWindowButOldOneDoesNot)
{
  sm::RecoveryWindow window;
  window.begin(0, second, 0, 0, 0);
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.observe(sm::AmclHealth::Healthy, 3 * second);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Recoverable, 2 * second));
  EXPECT_EQ(window.healthy_count(), 2U);
  EXPECT_TRUE(window.observe(sm::AmclHealth::Recoverable, 4 * second));
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_EQ(window.first_healthy_source_ns(), 0);
  window.observe(sm::AmclHealth::Healthy, 5 * second);
  window.observe(sm::AmclHealth::Fatal, 6 * second);
  EXPECT_EQ(window.healthy_count(), 0U);
  window.observe(sm::AmclHealth::Healthy, 7 * second);
  window.observe(sm::AmclHealth::Healthy, 7500000000LL);
  window.observe(sm::AmclHealth::Healthy, 8 * second);
  EXPECT_TRUE(window.healthy_ready());
  EXPECT_EQ(window.first_healthy_source_ns(), 7 * second);
}

TEST(MissionRecovery, DeadlineIsTotalWallTimeAndCannotBeRenewedByUpdates)
{
  sm::RecoveryWindow window;
  EXPECT_TRUE(window.expired(0));
  window.begin(100, second, 0, 0, 0);
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.observe(sm::AmclHealth::Recoverable, 3 * second);
  EXPECT_FALSE(window.expired(129.999));
  EXPECT_TRUE(window.expired(130));
  EXPECT_TRUE(window.expired(99));
  EXPECT_TRUE(window.expired(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(window.request_due(130, true));
}

TEST(MissionRecovery, HealthyResetPreservesDeadlineSourceWatermarkRequestBudgetAndAnchor)
{
  sm::RecoveryWindow window;
  window.begin(100, second, 1, 2, 0);
  window.request_started(100);
  window.request_finished();
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.observe(sm::AmclHealth::Healthy, 2500000000LL);
  window.observe(sm::AmclHealth::Healthy, 3 * second);
  ASSERT_TRUE(window.healthy_ready());
  window.reset_healthy();
  EXPECT_FALSE(window.healthy_ready());
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_EQ(window.first_healthy_source_ns(), 0);
  EXPECT_EQ(window.last_healthy_source_ns(), 0);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 2 * second));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 3 * second));
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 4 * second));
  EXPECT_EQ(window.first_healthy_source_ns(), 4 * second);
  EXPECT_EQ(window.request_count(), 1U);
  EXPECT_FALSE(window.request_due(100.5, true));
  EXPECT_TRUE(window.cumulative_jump(1.6, 2, 0, 0, 0));
  EXPECT_FALSE(window.expired(129.99));
  EXPECT_TRUE(window.expired(130));
}

TEST(MissionRecovery, SourceFloorRejectsQueuedPrestopHealthAndCannotRetreatOrRenewDeadline)
{
  sm::RecoveryWindow window;
  EXPECT_THROW(window.set_healthy_source_floor(second), std::invalid_argument);
  window.begin(100, second, 0, 0, 0);
  window.request_started(100);
  window.request_finished();
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.set_healthy_source_floor(5 * second);
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 3 * second));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 3500000000LL));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 4 * second));
  EXPECT_FALSE(window.healthy_ready());
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 5 * second));
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 5500000000LL));
  window.set_healthy_source_floor(5 * second);  // Same cutoff preserves valid sequence.
  EXPECT_EQ(window.healthy_count(), 2U);
  EXPECT_TRUE(window.observe(sm::AmclHealth::Healthy, 6 * second));
  EXPECT_TRUE(window.healthy_ready());
  EXPECT_THROW(window.set_healthy_source_floor(4 * second), std::invalid_argument);
  EXPECT_THROW(window.set_healthy_source_floor(0), std::invalid_argument);
  EXPECT_EQ(window.healthy_source_floor_ns(), 5 * second);
  EXPECT_EQ(window.request_count(), 1U);
  EXPECT_FALSE(window.expired(129.99));
  EXPECT_TRUE(window.expired(130));
  window.set_healthy_source_floor(7 * second);
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 5500000000LL));
  EXPECT_EQ(window.request_count(), 1U);
  EXPECT_TRUE(window.cumulative_jump(0.6, 0, 0, 0, 0));
  EXPECT_TRUE(window.expired(130));
}

TEST(MissionRecovery, GateLossAfterHealthyWindowRequiresNewStoppedSourceInterval)
{
  sm::RecoveryWindow window;
  window.begin(100, second, 0, 0, 0);
  window.set_healthy_source_floor(2 * second);
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.observe(sm::AmclHealth::Healthy, 2500000000LL);
  window.observe(sm::AmclHealth::Healthy, 3 * second);
  ASSERT_TRUE(window.healthy_ready());
  // A readiness/stop gate is lost after three healthy messages but before
  // resumption. Its earlier proof cannot survive a later stopped interval.
  window.reset_healthy();
  EXPECT_FALSE(window.healthy_ready());
  window.set_healthy_source_floor(5 * second);
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 4 * second));
  EXPECT_FALSE(window.observe(sm::AmclHealth::Healthy, 4500000000LL));
  EXPECT_FALSE(window.healthy_ready());
  window.observe(sm::AmclHealth::Healthy, 5 * second);
  window.observe(sm::AmclHealth::Healthy, 5500000000LL);
  EXPECT_FALSE(window.healthy_ready());
  window.observe(sm::AmclHealth::Healthy, 6 * second);
  EXPECT_TRUE(window.healthy_ready());
  EXPECT_EQ(window.first_healthy_source_ns(), 5 * second);
  EXPECT_EQ(window.last_healthy_source_ns(), 6 * second);
  EXPECT_TRUE(window.expired(130));
}

TEST(MissionRecovery, NomotionRequestsAreStoppedRateLimitedSingleFlightAndBounded)
{
  sm::RecoveryWindow window;
  window.begin(10, second, 0, 0, 0);
  EXPECT_FALSE(window.request_due(10, false));
  ASSERT_TRUE(window.request_due(10, true));
  window.request_started(10);
  EXPECT_FALSE(window.request_due(10.5, true));
  EXPECT_THROW(window.request_started(10.5), std::logic_error);
  EXPECT_FALSE(window.request_timed_out(10.999));
  EXPECT_TRUE(window.request_timed_out(11));
  window.request_finished();
  EXPECT_FALSE(window.request_timed_out(11));
  EXPECT_FALSE(window.request_due(10.999, true));
  EXPECT_TRUE(window.request_due(11, true));
  for (int i = 1; i < 10; ++i) {
    ASSERT_TRUE(window.request_due(10 + i, true));
    window.request_started(10 + i);
    window.request_finished();
  }
  EXPECT_EQ(window.request_count(), 10U);
  EXPECT_FALSE(window.request_due(20, true));
}

TEST(MissionRecovery, CumulativeEpochJumpUsesEntryAnchorAndWrappedYaw)
{
  sm::RecoveryWindow window;
  EXPECT_TRUE(window.cumulative_jump(0, 0, 0, 0, 0));
  window.begin(0, second, 1, 2, 0);
  EXPECT_FALSE(window.cumulative_jump(1.2, 2, 0, 0, 0));
  EXPECT_FALSE(window.cumulative_jump(1.4, 2, 0, 0, 0));
  EXPECT_TRUE(window.cumulative_jump(1.6, 2, 0, 0, 0));
  EXPECT_FALSE(window.cumulative_jump(1.5, 2, 0.35, 0, 0));
  EXPECT_TRUE(window.cumulative_jump(1, 2, 0.35001, 0, 0));
  EXPECT_TRUE(window.cumulative_jump(1, std::numeric_limits<double>::infinity(), 0, 0, 0));
  window.begin(0, second, 0, 0, 3.10);
  EXPECT_FALSE(window.cumulative_jump(0, 0, -3.10, 0, 0));
  EXPECT_TRUE(window.cumulative_jump(0, 0, -2.80, 0, 0));
}

TEST(MissionRecovery, BeginValidatesInputsAndResetsPriorRecoveryCounters)
{
  sm::RecoveryWindow window;
  EXPECT_THROW(window.begin(-1, second, 0, 0, 0), std::invalid_argument);
  EXPECT_THROW(window.begin(0, 0, 0, 0, 0), std::invalid_argument);
  EXPECT_THROW(window.begin(0, second, 0, 0,
    std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  window.begin(0, second, 0, 0, 0);
  window.request_started(0);
  window.observe(sm::AmclHealth::Healthy, 2 * second);
  window.begin(50, 4 * second, 1, 1, 1);
  EXPECT_EQ(window.request_count(), 0U);
  EXPECT_EQ(window.healthy_count(), 0U);
  EXPECT_TRUE(window.request_due(50, true));
  EXPECT_FALSE(window.expired(79.99));
  EXPECT_TRUE(window.expired(80));
}

TEST(MissionRecovery, InterruptedActionConsumesExistingBudgetAndOnlyOneRecovery)
{
  EXPECT_TRUE(sm::recovery_attempt_available(0, 2, 0));
  EXPECT_FALSE(sm::recovery_attempt_available(1, 2, 0));
  EXPECT_FALSE(sm::recovery_attempt_available(0, 2, 1));
  EXPECT_FALSE(sm::recovery_attempt_available(0, 1, 0));
  EXPECT_FALSE(sm::recovery_attempt_available(0, 0, 0));
  EXPECT_FALSE(sm::recovery_attempt_available(std::numeric_limits<std::size_t>::max(), 2, 0));
}

TEST(MissionRecovery, ResumesSameKindOfWorkAndRejectsTerminalOrUnknownStates)
{
  EXPECT_EQ(sm::recovery_resume_kind("traveling", "navigate"), sm::ResumeKind::Navigate);
  EXPECT_EQ(sm::recovery_resume_kind("returning_home", "navigate"), sm::ResumeKind::Navigate);
  EXPECT_EQ(sm::recovery_resume_kind("turning", "spin"), sm::ResumeKind::Turn);
  for (const auto * state : {"arrival_verification", "settling", "collecting_views"}) {
    EXPECT_EQ(sm::recovery_resume_kind(state, "spin"), sm::ResumeKind::VerifyArrival);
  }
  EXPECT_EQ(sm::recovery_resume_kind("draining_delayed_observations", ""),
    sm::ResumeKind::Drain);
  EXPECT_EQ(sm::recovery_resume_kind("recovery", "navigate"), sm::ResumeKind::Navigate);
  EXPECT_EQ(sm::recovery_resume_kind("recovery", "spin"), sm::ResumeKind::Turn);
  EXPECT_EQ(sm::recovery_resume_kind("recovery", ""), sm::ResumeKind::Fail);
  EXPECT_EQ(sm::recovery_resume_kind("completed", "navigate"), sm::ResumeKind::Fail);
  EXPECT_EQ(sm::recovery_resume_kind("unknown", "spin"), sm::ResumeKind::Fail);
}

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

TEST(MissionView, PositionOnlyArrivalAtWrongHeadingNeedsAlignmentBeforeCredit)
{
  const auto navigation = sm::navigation_goal_policy(0.05);
  const sm::ViewPolicy view_policy;
  EXPECT_NEAR(view_policy.heading_tolerance_rad, 3.14159265358979323846 / 18, 1e-15);
  // Historical first inner-XY arrival had these error magnitudes. Reuse them
  // at arbitrary test coordinates; this is not a navigation/spin replay.
  constexpr double xy_error = 0.015935, wrong_yaw = 2.384342;
  EXPECT_LT(xy_error, navigation.xy_tolerance_m);
  EXPECT_LT(sm::angle_error(wrong_yaw, 0), navigation.yaw_tolerance_rad);
  EXPECT_GT(sm::angle_error(wrong_yaw, 0), view_policy.heading_tolerance_rad);
  const auto at_position = [](int64_t stamp, double yaw) {
      auto sample = pose(stamp, yaw);
      sample.x += xy_error;
      return sample;
    };

  sm::ViewEvidence view;
  view.begin({2, 3, 0, 0.05}, second);
  EXPECT_FALSE(view.update(second, at_position(second, wrong_yaw)));
  EXPECT_EQ(view.last_reason(), "heading_gate");
  EXPECT_FALSE(view.observe(second, at_position(second, wrong_yaw), second));
  EXPECT_EQ(view.images(), 0U);
  EXPECT_FALSE(view.complete(2 * second));

  // Only after alignment may the unchanged settling, image and dwell gates
  // accumulate credit. No prior position-action success supplies that credit.
  for (int64_t stamp = 2 * second; stamp <= 4500000000LL; stamp += 100000000LL) {
    ASSERT_TRUE(view.update(stamp, at_position(stamp, 0)));
    if (stamp == 2600000000LL || stamp == 3100000000LL) {
      EXPECT_TRUE(view.observe(stamp, at_position(stamp, 0), stamp));
    }
  }
  EXPECT_EQ(view.images(), 2U);
  EXPECT_TRUE(view.complete(4500000000LL));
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

TEST(MissionView, TightArrivalDriftErasesCreditAndCorrectedViewNeedsNewSourceEvidence)
{
  constexpr double pi = 3.14159265358979323846;
  const sm::ViewTarget target{3.875, -15.655, pi, 0.05};
  // The smoke07 heading-4 arrival was valid, but that did not guarantee its
  // later stationary poses stayed inside the tight gate. The outside pose
  // below is a representative 0.051 m test input, not a measured drift size.
  const auto arrival = [](int64_t stamp) {
      return sm::PoseSample{3.857878069645767, -15.65057565229761,
      -2.9917521994685776, 0, 0, stamp};
    };
  const auto corrected = [pi](int64_t stamp) {
      return sm::PoseSample{3.875, -15.655, pi, 0, 0, stamp};
    };
  EXPECT_NEAR(std::hypot(arrival(second).x - target.x, arrival(second).y - target.y),
    0.0176843250266119, 1e-12);
  sm::ViewEvidence view;
  view.begin(target, second);
  for (auto stamp = second; stamp <= 2 * second; stamp += 100000000LL) {
    ASSERT_TRUE(view.update(stamp, arrival(stamp)));
  }
  ASSERT_TRUE(view.observe(1600000000LL, arrival(1600000000LL), 2 * second));
  ASSERT_TRUE(view.observe(1800000000LL, arrival(1800000000LL), 2 * second));
  ASSERT_EQ(view.images(), 2U);
  EXPECT_FALSE(view.complete(2 * second));

  auto outside = corrected(2100000000LL);
  outside.x += 0.051;
  EXPECT_FALSE(view.update(2100000000LL, outside));
  EXPECT_EQ(view.last_reason(), "position_gate");
  EXPECT_EQ(view.images(), 0U);
  EXPECT_TRUE(view.source_stamps().empty());
  EXPECT_EQ(view.stationary_since_ns(), 0);
  EXPECT_FALSE(view.complete(2100000000LL));

  // Ordinary navigation/arrival verification precedes this new view. Earlier
  // source images remain ineligible even if delivered after the corrected pose.
  view.begin(target, 4 * second);
  ASSERT_TRUE(view.update(4 * second, corrected(4 * second)));
  EXPECT_EQ(view.settled_after_ns(), 4500000000LL);
  EXPECT_FALSE(view.observe(1800000000LL, arrival(1800000000LL), 4 * second));
  ASSERT_TRUE(view.update(4400000000LL, corrected(4400000000LL)));
  EXPECT_FALSE(view.observe(4400000000LL, corrected(4400000000LL), 4400000000LL));
  ASSERT_TRUE(view.update(4500000000LL, corrected(4500000000LL)));
  EXPECT_FALSE(view.observe(4500000000LL, corrected(4500000000LL), 4500000000LL));
  ASSERT_TRUE(view.update(5 * second, corrected(5 * second)));
  ASSERT_TRUE(view.observe(5 * second, corrected(5 * second), 5 * second));
  ASSERT_TRUE(view.update(5500000000LL, corrected(5500000000LL)));
  ASSERT_TRUE(view.observe(5500000000LL, corrected(5500000000LL), 5500000000LL));
  EXPECT_FALSE(view.observe(5500000000LL, corrected(5500000000LL), 5500000000LL));
  EXPECT_EQ(view.images(), 2U);
  ASSERT_TRUE(view.update(6 * second, corrected(6 * second)));
  ASSERT_TRUE(view.update(6400000000LL, corrected(6400000000LL)));
  EXPECT_FALSE(view.complete(6499999999LL));
  EXPECT_FALSE(view.complete(6500000000LL));
  ASSERT_TRUE(view.update(6500000000LL, corrected(6500000000LL)));
  EXPECT_TRUE(view.complete(6500000000LL));
  EXPECT_EQ(view.source_stamps(), (std::vector<int64_t>{5 * second, 5500000000LL}));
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

TEST(MissionCompletion, PositionOnlyHomeArrivalDoesNotRelaxFinalYawAcceptance)
{
  auto evidence = successful_return();
  const auto navigation = sm::navigation_goal_policy(evidence.home_xy_tolerance_m);
  evidence.home_xy_error_m = navigation.xy_tolerance_m / 2;
  evidence.home_yaw_error_rad = 2.384342;
  EXPECT_LT(evidence.home_xy_error_m, navigation.xy_tolerance_m);
  EXPECT_LT(evidence.home_yaw_error_rad, navigation.yaw_tolerance_rad);
  EXPECT_DOUBLE_EQ(evidence.home_yaw_tolerance_rad, 0.10);
  std::string reason;
  EXPECT_FALSE(sm::can_complete(evidence, &reason));
  EXPECT_EQ(reason, "home_yaw_gate");
  evidence.home_yaw_error_rad = 0.100001;
  EXPECT_FALSE(sm::can_complete(evidence, &reason));
  EXPECT_EQ(reason, "home_yaw_gate");
  evidence.home_yaw_error_rad = 0.10;
  EXPECT_TRUE(sm::can_complete(evidence, &reason));
  EXPECT_TRUE(reason.empty());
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
