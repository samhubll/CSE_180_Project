// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <limits>
#include "gtest/gtest.h"
#include "search/goal_stability.hpp"

namespace
{
const search::GoalKey goal{1, 2, 0, 0, 0, 0, 1};
const search::GoalCriteria criteria{0.02, 3.2, 0.01, 0.02, 0, 0};
constexpr int64_t second = 1000000000LL;
bool sample(search::GoalStability & dwell, int64_t time, bool qualified = true)
{return dwell.update(time, true, qualified, goal, criteria);}
}  // namespace

TEST(GoalStability, RejectsObservedTransientFourteenHundredths)
{
  search::GoalStability dwell;
  EXPECT_FALSE(sample(dwell, second));
  EXPECT_FALSE(sample(dwell, second + 140000000));
  EXPECT_FALSE(sample(dwell, second + 144000000, false));
  EXPECT_FALSE(sample(dwell, 2 * second));
}

TEST(GoalStability, RequiresFullSecondOfConsecutiveQualifiedSamples)
{
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(sample(dwell, second + i * 50000000));
                                                                                   }
  EXPECT_TRUE(sample(dwell, 2 * second));
}

TEST(GoalStability, SameGoalReplanResetCanCarryOnlyRevalidatedRecentEvidence)
{
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(sample(dwell, second + i * 50000000));
                                                                                   }
  // StableGoalChecker::reset resets the base latch; next query uses can_carry.
  EXPECT_TRUE(dwell.can_carry(2 * second, goal, criteria));
  EXPECT_TRUE(sample(dwell, 2 * second));
  EXPECT_TRUE(dwell.can_carry(2 * second + 50000000, goal, criteria));
  EXPECT_TRUE(sample(dwell, 2 * second + 50000000));
}

TEST(GoalStability, ChangedGoalAndStaleResetLoseCredit)
{
  search::GoalStability dwell;
  for (int i = 0; i <= 20; ++i) {
    sample(dwell, second + i * 50000000);
                                                                      }
  auto moved = goal; moved[0] += 0.001;
  EXPECT_FALSE(dwell.can_carry(2050000000LL, moved, criteria));
  EXPECT_FALSE(dwell.update(2050000000LL, true, true, moved, criteria));
  EXPECT_FALSE(dwell.can_carry(2300000001LL, moved, criteria));
  EXPECT_FALSE(dwell.update(2300000001LL, true, true, moved, criteria));
}

TEST(GoalStability, RepeatedSameGoalReplansAndIdenticalActionKeepOnlyRecentEvidence)
{
  search::GoalStability dwell;
  for (int i = 0; i <= 60; ++i) {
    const auto time = second + i * 50000000LL;
    // Replan every 0.8 simulated seconds: 1 wall Hz at an example RTF of 0.8.
    // The plugin resets its base latch, then uses this predicate on next query.
    if (i > 0 && i % 16 == 0) {EXPECT_TRUE(dwell.can_carry(time, goal, criteria));}
    EXPECT_EQ(sample(dwell, time), i >= 20);
  }
  // GoalChecker has no action ID. An identical new action may retain recent
  // continuous physical evidence, but never independent Search image credit.
  EXPECT_TRUE(dwell.can_carry(4050000000LL, goal, criteria));
  EXPECT_TRUE(sample(dwell, 4050000000LL));
  EXPECT_FALSE(dwell.can_carry(4300000001LL, goal, criteria));
  EXPECT_FALSE(sample(dwell, 4300000001LL));
}

TEST(GoalStability, TighteningCriteriaCannotBorrowEarlierLooseSamples)
{
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    sample(dwell, second + i * 50000000);
                                                                     }
  auto tight = criteria; tight[0] = 0.01;
  EXPECT_FALSE(dwell.update(2 * second, true, true, goal, tight));
  for (int i = 1; i < 20; ++i) {
    EXPECT_FALSE(dwell.update(2 * second + i * 50000000, true, true, goal, tight));
  }
  EXPECT_TRUE(dwell.update(3 * second, true, true, goal, tight));
}

TEST(GoalStability, AnyEffectiveToleranceOrModeChangeRestartsDwell)
{
  for (std::size_t k = 0; k < criteria.size(); ++k) {
    search::GoalStability dwell;
    for (int i = 0; i < 20; ++i) {
      sample(dwell, second + i * 50000000);
    }
    auto changed = criteria; changed[k] += 0.001;
    EXPECT_FALSE(dwell.update(2 * second, true, true, goal, changed));
  }
}

TEST(GoalStability, BadPoseOrSpeedQualificationClearsContinuousHistory)
{
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    sample(dwell, second + i * 50000000);
                                                                     }
  EXPECT_FALSE(sample(dwell, 2 * second, false));
  EXPECT_FALSE(sample(dwell, 2050000000LL));
}

TEST(GoalStability, InactiveZeroAndBackwardClockFailClosed)
{
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    sample(dwell, second + i * 50000000);
                                                                     }
  EXPECT_FALSE(dwell.update(2 * second, false, true, goal, criteria));
  EXPECT_FALSE(sample(dwell, 0));
  EXPECT_FALSE(sample(dwell, -1));
  EXPECT_FALSE(sample(dwell, 2 * second));
  EXPECT_FALSE(sample(dwell, second));
  EXPECT_FALSE(sample(dwell, second + 50000000));
}

TEST(GoalStability, PausedOrUnobservedClockCannotAccumulateTime)
{
  search::GoalStability dwell;
  EXPECT_FALSE(sample(dwell, second));
  for (int i = 0; i < 30; ++i) {
    EXPECT_FALSE(sample(dwell, second));
                                                                    }
  EXPECT_FALSE(sample(dwell, 3 * second));
}

TEST(GoalStability, QuaternionSignsEquivalentButChangedYawIsNewGoal)
{
  auto opposite = goal; opposite[6] = -1;
  EXPECT_TRUE(search::same_goal(goal, opposite));
  auto rotated = goal; rotated[5] = std::sin(0.001); rotated[6] = std::cos(0.001);
  EXPECT_FALSE(search::same_goal(goal, rotated));
}

TEST(GoalStability, InvalidGoalsAndCriteriaNeverCarryOrQualify)
{
  search::GoalStability dwell; sample(dwell, second);
  auto bad = goal; bad[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(search::same_goal(goal, bad));
  EXPECT_FALSE(dwell.can_carry(1050000000LL, bad, criteria));
  EXPECT_FALSE(dwell.update(1050000000LL, true, true, bad, criteria));
  bad = goal; bad[6] = 0; EXPECT_FALSE(search::valid_goal(bad));
  bad = goal; bad[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(search::valid_goal(bad));
  auto invalid = criteria; invalid[2] = -0.1;
  EXPECT_FALSE(dwell.update(2 * second, true, true, goal, invalid));
  invalid[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(dwell.can_carry(2 * second, goal, invalid));
}

TEST(GoalStability, DurationValidationAndExplicitClear)
{
  EXPECT_THROW(search::GoalStability(0), std::invalid_argument);
  EXPECT_THROW(search::GoalStability(3.001), std::invalid_argument);
  EXPECT_THROW(search::GoalStability(std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);
  EXPECT_NO_THROW(search::GoalStability(0.1));
  EXPECT_NO_THROW(search::GoalStability(3.0));
  search::GoalStability dwell;
  for (int i = 0; i < 20; ++i) {
    sample(dwell, second + i * 50000000);
                                                                     }
  dwell.clear(); EXPECT_FALSE(sample(dwell, 2 * second));
}
