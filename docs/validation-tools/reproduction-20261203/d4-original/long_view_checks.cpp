// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Synthetic pure-policy checks only: no ROS/Gazebo initialization or motion.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "search/coverage_plan.hpp"
#include "search/heading_feedback.hpp"
#include "search/e7_long_view_policy.hpp"
using namespace search_mission;
int main()
{
  int checks = 0;
  auto check = [&](bool condition, const char * name) {
      if (!condition) {throw std::runtime_error(name);}
      ++checks;
    };
  const auto policy = e7_validation_long_view_policy();
  check(policy.minimum_images == 20, "twenty distinct images required");
  check(policy.dwell_ns == 10000000000LL, "ten simulated second dwell");
  const ViewPolicy normal;
  check(normal.minimum_images == 2 && normal.dwell_ns == 2000000000LL,
    "normal production policy unchanged");
  check(policy.settle_ns == normal.settle_ns &&
    policy.heading_tolerance_rad == normal.heading_tolerance_rad &&
    policy.max_image_age_ns == normal.max_image_age_ns &&
    policy.max_current_pose_age_ns == normal.max_current_pose_age_ns &&
    policy.max_update_gap_ns == normal.max_update_gap_ns &&
    policy.max_linear_speed_mps == normal.max_linear_speed_mps &&
    policy.max_angular_speed_rps == normal.max_angular_speed_rps,
    "all geometry/time/stopped gates preserved");
  ViewEvidence view(policy);
  ViewTarget target{1, 2, 0, 0.05};
  PoseSample pose{1, 2, 0, 0, 0, 1000000000LL};
  view.begin(target, pose.source_ns);
  for (int i = 0; i <= 105; ++i) {
    const auto source = 1000000000LL + i * 100000000LL;
    pose.source_ns = source;
    check(view.update(source, pose), "fresh stationary source update");
    if (i >= 10 && i <= 100 && i % 5 == 0) {
      check(view.observe(source, pose, source), "valid distinct source image accepted");
    }
    check(!view.complete(source), "nineteen images cannot complete even with full dwell");
  }
  check(view.images() == 19, "nineteen source images retained");
  PoseSample duplicate = pose;
  duplicate.source_ns = 11000000000LL;
  check(!view.observe(duplicate.source_ns, duplicate, pose.source_ns) && view.images() == 19,
    "duplicate source cannot reach twenty");
  check(view.observe(pose.source_ns, pose, pose.source_ns) && view.complete(pose.source_ns),
    "twentieth distinct image with full fresh dwell completes");
  pose.x = 1.051; pose.source_ns += 100000000LL;
  check(!view.update(pose.source_ns, pose) && view.images() == 0,
    "fresh out-of-gate drift clears all twenty source credits");
  check(!view.complete(pose.source_ns), "invalidated hold cannot complete");
  pose.x = 1; pose.source_ns += 100000000LL;
  view.begin(target, pose.source_ns);
  check(view.update(pose.source_ns, pose), "corrected hold begins new evidence epoch");
  check(!view.observe(11000000000LL, duplicate, pose.source_ns),
    "old source after correction remains ineligible");
  check(view.images() == 0 && !view.complete(pose.source_ns), "full new hold required");
  HeadingFeedback heading_budget;
  heading_budget.begin(0, 45, 2, 245);
  check(heading_budget.pause_navigation(10), "current controller supports bounded navigation pause");
  check(std::abs(heading_budget.remaining(210)-35)<1e-9, "paused navigation does not consume active heading time");
  check(!heading_budget.next(210, 1, 0).has_value(), "no Spin while navigation budget is paused");
  check(heading_budget.resume_heading(210), "heading resumes after navigation terminal");
  check(std::abs(heading_budget.remaining(215)-30)<1e-9, "resumed heading charges wall time");
  check(heading_budget.pause_navigation(215), "second bounded corrective navigation pause");
  check(heading_budget.resume_heading(300), "second navigation terminal resumes heading");
  check(!heading_budget.pause_navigation(301), "pause count cannot be replenished");
  check(heading_budget.expired(331), "original active heading budget remains finite");
  const auto first_tight = navigation_goal_policy(0.05);
  const auto retry_tight = navigation_goal_policy(0.05, true);
  check(0.032663 > first_tight.xy_tolerance_m && 0.037688 < retry_tight.xy_tolerance_m,
    "new candidate retry alone admits the actually observed stopped-window interval");
  check(retry_tight.xy_tolerance_m < 0.05 && retry_tight.progress_radius_m == retry_tight.xy_tolerance_m,
    "candidate retry leaves the strict outer view gate and matching progress radius");
  check(navigation_goal_policy(0.25, true).xy_tolerance_m == 0.10,
    "ordinary retry preserves the candidate inner cap");
  const auto & route = search_coverage::warehouse_waypoints();
  check(route.size() == 74, "frozen seventy-four-stop route");
  struct Expected {int stop, heading; double x, y, yaw;};
  for (const auto e : {Expected{38,5,-3.35,24.55,-2.356194490192345},
      Expected{39,5,-3.775,24.545,-2.159844949342983},
      Expected{56,6,13.265,13.055,-1.570796326794897},
      Expected{56,7,13.265,13.055,-0.785398163397449},
      Expected{51,2,-9.121,19.739,2.159844949342983}})
  {
    const auto & point = route.at(e.stop - 1);
    const auto heading = search_coverage::wrap_angle(
      point.yaw + search_coverage::kScanOffsetsRad.at(e.heading));
    check(std::abs(point.x-e.x)<1e-9 && std::abs(point.y-e.y)<1e-9 &&
      angle_error(heading,e.yaw)<1e-9, "listed E7 existing stop/heading matches compiled geometry");
    std::cout << "stop=" << e.stop << " local_waypoint=1 heading=" << e.heading <<
      " x=" << point.x << " y=" << point.y << " yaw=" << heading << '\n';
  }
  std::cout << checks << " synthetic policy checks passed; ROS/Gazebo not initialized; live UNRUN\n";
}
