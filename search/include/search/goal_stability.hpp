// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__GOAL_STABILITY_HPP_
#define SEARCH__GOAL_STABILITY_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace search
{
// XYZ and a normalized XYZW quaternion; q and -q denote the same goal.
using GoalKey = std::array<double, 7>;
using GoalCriteria = std::array<double, 6>;

inline bool valid_goal(const GoalKey & goal)
{
  double norm = 0;
  for (std::size_t i = 0; i < goal.size(); ++i) {
    if (!std::isfinite(goal[i])) {return false;}
    if (i >= 3) {norm += goal[i] * goal[i];}
  }
  return std::abs(norm - 1.0) <= 1e-6;
}

inline bool same_goal(const GoalKey & a, const GoalKey & b)
{
  if (!valid_goal(a) || !valid_goal(b)) {return false;}
  bool equal = true, opposite = true;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (i < 3 && std::abs(a[i] - b[i]) > 1e-9) {return false;}
    if (i >= 3) {
      equal = equal && std::abs(a[i] - b[i]) <= 1e-9;
      opposite = opposite && std::abs(a[i] + b[i]) <= 1e-9;
    }
  }
  return equal || opposite;
}

class GoalStability
{
public:
  explicit GoalStability(double seconds = 1.0) {set_duration(seconds);}
  void set_duration(double seconds)
  {
    if (!std::isfinite(seconds) || seconds < 0.1 || seconds > 3.0) {
      throw std::invalid_argument("settle_duration must be finite and in [0.1,3.0]");
    }
    duration_ns_ = static_cast<int64_t>(std::llround(seconds * 1e9)); clear();
  }
  void clear() {started_ns_ = last_ns_ = 0; have_sample_ = false;}
  bool can_carry(int64_t now, const GoalKey & goal, const GoalCriteria & criteria) const
  {
    for (double value : criteria) {
      if (!std::isfinite(value) || value < 0) {return false;}
    }
    return have_sample_ && now > 0 && now >= last_ns_ && now - last_ns_ <= 250000000LL &&
           same_goal(goal_, goal) && criteria_ == criteria;
  }
  bool update(
    int64_t now, bool active_ros_clock, bool qualified,
    const GoalKey & goal, const GoalCriteria & criteria)
  {
    bool valid = active_ros_clock && now > 0 && qualified && valid_goal(goal);
    for (double value : criteria) {valid = valid && std::isfinite(value) && value >= 0;}
    if (!valid || (have_sample_ && now < last_ns_)) {clear(); return false;}
    if (!can_carry(now, goal, criteria)) {started_ns_ = now;}
    goal_ = goal; criteria_ = criteria; last_ns_ = now; have_sample_ = true;
    return now - started_ns_ >= duration_ns_;
  }

private:
  int64_t duration_ns_ = 1000000000LL, started_ns_ = 0, last_ns_ = 0;
  bool have_sample_ = false;
  GoalKey goal_{};
  GoalCriteria criteria_{};
};
}  // namespace search
#endif  // SEARCH__GOAL_STABILITY_HPP_
