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
// localization waits. Only actual pose verification ends the phase. This
// budget never grants view/home acceptance or supplies a localization pose.
class HeadingFeedback
{
public:
  void begin(double wall_sec, double timeout_sec)
  {
    if (active_ || !std::isfinite(wall_sec) || wall_sec < 0 ||
      !std::isfinite(timeout_sec) || timeout_sec <= 0 ||
      timeout_sec > kMaximumHeadingPhaseWallSec)
    {throw std::invalid_argument("Invalid or restarted heading phase");}
    active_ = true;
    begun_wall_ = wall_sec;
    timeout_sec_ = timeout_sec;
    segments_ = 0;
  }
  void clear() {active_ = false; segments_ = 0;}
  bool active() const {return active_;}
  std::size_t segments() const {return segments_;}
  double remaining(double wall_sec) const
  {
    if (!active_ || !std::isfinite(wall_sec) || wall_sec < begun_wall_) {return 0;}
    return std::max(0.0, timeout_sec_ - (wall_sec - begun_wall_));
  }
  bool expired(double wall_sec) const {return active_ && remaining(wall_sec) <= 0;}
  std::optional<double> next(double wall_sec, double target_yaw, double current_yaw)
  {
    if (!active_ || expired(wall_sec) || segments_ >= kMaximumHeadingSegments ||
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
  bool active_ = false;
  double begun_wall_ = 0, timeout_sec_ = 0;
  std::size_t segments_ = 0;
};
}  // namespace search_mission

#endif  // SEARCH__HEADING_FEEDBACK_HPP_
