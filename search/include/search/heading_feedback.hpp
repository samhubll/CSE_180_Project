// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__HEADING_FEEDBACK_HPP_
#define SEARCH__HEADING_FEEDBACK_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>

namespace search_mission
{
inline constexpr double kMaximumHeadingSegmentRad = 0.7853981633974483;
inline constexpr std::size_t kMaximumHeadingSegments = 8;
inline constexpr double kMaximumHeadingPhaseWallSec = 45.0;

// One heading phase keeps its budget through partial successes, retries and
// localization waits. Only a separately bounded corrective Navigate can pause
// active heading time. An overall wall bound also applies while paused. This
// budget never grants view/home acceptance or supplies a localization pose.
class HeadingFeedback
{
public:
  void begin(
    double wall_sec, double timeout_sec, std::size_t navigation_pauses = 0,
    double navigation_allowance_sec = 0)
  {
    const double overall = timeout_sec + navigation_pauses * navigation_allowance_sec;
    if (active_ || !std::isfinite(wall_sec) || wall_sec < 0 ||
      !std::isfinite(timeout_sec) || timeout_sec <= 0 ||
      timeout_sec > kMaximumHeadingPhaseWallSec || navigation_pauses > 3 ||
      !std::isfinite(navigation_allowance_sec) || navigation_allowance_sec < 0 ||
      (navigation_pauses > 0 && navigation_allowance_sec <= 0) || !std::isfinite(overall))
    {throw std::invalid_argument("Invalid or restarted heading phase");}
    active_ = true;
    paused_ = false;
    clock_valid_ = true;
    begun_wall_ = accounted_wall_ = wall_sec;
    charged_sec_ = 0;
    timeout_sec_ = timeout_sec;
    overall_sec_ = overall;
    maximum_navigation_pauses_ = navigation_pauses;
    navigation_pauses_ = 0;
    segments_ = 0;
  }
  void clear() {active_ = paused_ = false; segments_ = navigation_pauses_ = 0;}
  bool active() const {return active_;}
  bool paused_for_navigation() const {return paused_;}
  std::size_t segments() const {return segments_;}
  std::size_t navigation_pauses() const {return navigation_pauses_;}
  double overall_wall_limit() const {return overall_sec_;}
  double remaining(double wall_sec)
  {
    if (!active_) {return 0;}
    if (!clock_valid_ || !std::isfinite(wall_sec) || wall_sec < accounted_wall_) {
      clock_valid_ = false;
      return 0;
    }
    if (!paused_) {charged_sec_ += wall_sec - accounted_wall_;}
    accounted_wall_ = wall_sec;
    return std::max(0.0, std::min(timeout_sec_ - charged_sec_,
             overall_sec_ - (wall_sec - begun_wall_)));
  }
  bool expired(double wall_sec) {return active_ && remaining(wall_sec) <= 0;}
  bool pause_navigation(double wall_sec)
  {
    if (remaining(wall_sec) <= 0) {return false;}
    if (!paused_) {
      if (navigation_pauses_ >= maximum_navigation_pauses_) {return false;}
      ++navigation_pauses_;
      paused_ = true;
    }
    return true;
  }
  bool resume_heading(double wall_sec)
  {
    if (remaining(wall_sec) <= 0) {return false;}
    paused_ = false;
    return true;
  }
  std::optional<double> next(double wall_sec, double target_yaw, double current_yaw)
  {
    if (!active_ || expired(wall_sec) || paused_ || segments_ >= kMaximumHeadingSegments ||
      !std::isfinite(target_yaw) || !std::isfinite(current_yaw)) {return std::nullopt;}
    const double two_pi = 6.283185307179586;
    const double delta = std::remainder(target_yaw, two_pi) -
      std::remainder(current_yaw, two_pi);
    const double error = std::atan2(std::sin(delta), std::cos(delta));
    if (error == 0) {return std::nullopt;}
    ++segments_;
    return std::clamp(error, -kMaximumHeadingSegmentRad, kMaximumHeadingSegmentRad);
  }

private:
  bool active_ = false, paused_ = false, clock_valid_ = true;
  double begun_wall_ = 0, accounted_wall_ = 0, charged_sec_ = 0;
  double timeout_sec_ = 0, overall_sec_ = 0;
  std::size_t segments_ = 0, navigation_pauses_ = 0, maximum_navigation_pauses_ = 0;
};
}  // namespace search_mission

#endif  // SEARCH__HEADING_FEEDBACK_HPP_
