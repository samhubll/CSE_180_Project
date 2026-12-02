// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__LOCALIZATION_STARTUP_HPP_
#define SEARCH__LOCALIZATION_STARTUP_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace search
{
// The normal prior in Nav2 AMCL 1.3.12 initOdometry(), not a fitted accuracy.
inline constexpr double kInitialPositionVariance = 0.25;
inline constexpr double kInitialYawSigma = 0.2617993877991494;
inline constexpr double kInitialYawVariance = kInitialYawSigma * kInitialYawSigma;

struct LocalizationPrior
{
  double x = 0, y = 0, yaw = 0;
  std::string frame;
  bool simulated_time = false, automatic_pose = true;
};

inline bool valid_startup_prior(const LocalizationPrior & prior)
{
  return std::isfinite(prior.x) && std::isfinite(prior.y) &&
         std::isfinite(prior.yaw) && prior.frame == "map" &&
         prior.simulated_time && !prior.automatic_pose;
}

inline bool valid_initialization_response(
  int64_t source_ns, int64_t published_ns, int64_t now_ns,
  const std::string & frame, const std::array<double, 7> & pose,
  const std::array<double, 36> & covariance)
{
  const double norm = pose[3] * pose[3] + pose[4] * pose[4] +
    pose[5] * pose[5] + pose[6] * pose[6];
  return published_ns > 0 && source_ns >= published_ns && source_ns <= now_ns &&
         frame == "map" &&
         std::all_of(pose.begin(), pose.end(), [](double v) {return std::isfinite(v);}) &&
         std::isfinite(norm) && std::abs(norm - 1) < 1e-3 &&
         std::all_of(covariance.begin(), covariance.end(), [](double v) {
             return std::isfinite(v);
      }) &&
         covariance[0] > 0 && covariance[7] > 0 && covariance[35] > 0;
}

// Publication is one-shot and requires a recently progressing simulated clock.
// A rewind or a previously observed AMCL pose prevents startup initialization.
class LocalizationStartup
{
public:
  void observe_clock(int64_t ns, bool active, double wall)
  {
    if (!std::isfinite(wall) || wall < 0 || ns < 0 || wall < previous_wall_ ||
      (previous_ns_ > 0 && ns < previous_ns_))
    {
      invalid_ = true;
    }
    if (active && ns > 0 && ns > previous_ns_) {
      progressed_ = previous_ns_ > 0;
      last_progress_wall_ = wall;
    }
    active_ = active;
    previous_ns_ = ns;
    previous_wall_ = wall;
  }
  bool claim_publish(
    const LocalizationPrior & prior, bool amcl_active, bool amcl_subscriber,
    bool preexisting_pose, double wall)
  {
    if (published_ || invalid_ || !active_ || !progressed_ || previous_ns_ <= 0 ||
      !std::isfinite(wall) || wall < last_progress_wall_ ||
      wall - last_progress_wall_ > 2.0 || !valid_startup_prior(prior) ||
      !amcl_active || !amcl_subscriber || preexisting_pose)
    {return false;}
    published_ = true;
    return true;
  }
  bool clock_rewound() const {return invalid_;}

private:
  int64_t previous_ns_ = 0;
  double last_progress_wall_ = 0, previous_wall_ = 0;
  bool active_ = false, progressed_ = false, invalid_ = false, published_ = false;
};
}  // namespace search
#endif  // SEARCH__LOCALIZATION_STARTUP_HPP_
