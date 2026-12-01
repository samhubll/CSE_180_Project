// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline only. Tighter outer camera-origin envelope; no production changes.
#pragma once
#define JOINT_CELL_NO_MAIN
#include "joint-cell-proof.cpp"

void load_refined_views()
{
  load_views();
  for(auto & v:views) {
    v.disk.clear();
    std::array<V, 128> normals;
    std::array<double, 128> supports;
    for(int k = 0; k < 128; k++) {
      double a = 2 * pi * k / 128;
      normals[k] = {cos(a), sin(a), 0};
      double angle = std::abs(sc::wrap_angle(v.yaw - a));
      supports[k] = v.x * cos(a) + v.y * sin(a) -
        .0596 * cos(std::min(pi, angle + sc::kMaximumHeadingErrorRad)) + v.gate;
    }
    // Adjacent supporting half-planes enclose the complete disk + mount arc.
    for(int k = 0; k < 128; k++) {
      int j = (k + 1) % 128;
      V a = normals[k], b = normals[j];
      double det = a.x * b.y - a.y * b.x;
      v.disk.push_back({(supports[k] * b.y - a.y * supports[j]) / det,
          (a.x * supports[j] - supports[k] * b.x) / det, 0});
    }
  }
}
int refined_visible_cell(V center, double half)
{
  double targetr = sqrt(2) * half;
  for(size_t vi = 0; vi < views.size(); vi++) {
    auto & v = views[vi];
    double dx = center.x - v.x, dy = center.y - v.y, base_r = std::hypot(dx, dy),
      camera_r = std::hypot(center.x - v.cam.x, center.y - v.cam.y), totalr = v.camradius + targetr;
    (void)camera_r;
    (void)totalr;
    double angle = std::abs(sc::wrap_angle(std::atan2(dy, dx) - v.yaw));
    double near = std::sqrt(base_r * base_r + .0596 * .0596 +
  2 * base_r * .0596 * cos(std::min(pi, angle + sc::kMaximumHeadingErrorRad))) -
      v.gate - targetr;
    double far = std::sqrt(base_r * base_r + .0596 * .0596 +
  2 * base_r * .0596 * cos(std::max(0., angle - sc::kMaximumHeadingErrorRad))) +
      v.gate + targetr;
    if(near < sc::kMinimumUsableRangeM || far > sc::kUsableRangeM) {continue;}
    if(base_r <= v.gate + targetr) {
      continue;
    }
    double heading_bound = angle + sc::kMaximumHeadingErrorRad;
    if(heading_bound >= pi) {
      continue;
    }
    double min_depth = base_r * cos(heading_bound) - v.gate - targetr + .0596;
    if(min_depth < sc::kMinimumUsableOpticalDepthM) {
      continue;
    }
    double angle_bound = angle + asin((v.gate + targetr) / base_r) + sc::kMaximumHeadingErrorRad;
    if(angle_bound > sc::kHorizontalFovRad / 2) {
      continue;
    }
    auto points = v.disk;
    for(double x:{center.x - half, center.x + half}) {
      for(double y:{center.y - half, center.y + half}) {
        points.push_back({x, y, 0});
      }
    }
    if(clear_fan(hull(points))) {
      return vi;
    }
  }
  return -1;
}
