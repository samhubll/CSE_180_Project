// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline map-point analysis only; geometry targets are not person placements.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)
#include <chrono>
int main(int argc, char ** argv)
{
  const std::string map_path = argc >
    1 ? argv[1] : "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";

  const std::string output_prefix = argc > 2 ? argv[2] : "/tmp/coverage-proof";

  auto begin = std::chrono::steady_clock::now();
  Grid g(map_path);

  auto comp = g.connected({2.12, -21.3}, .45);
  const auto & route = sc::warehouse_waypoints();

  std::vector<FloorPoint> targets;
  for (int y = 2; y < g.height; y += 5) {
    for (int x = 2; x < g.width; x += 5) {
      int i = y * g.width + x;
      if (comp[i]) {
        targets.push_back({g.point(i), i, true});

      }
    }
  }
  std::ofstream misses(output_prefix + "-gaps.csv"), witnesses(output_prefix + "-witnesses.csv");
  if (!misses || !witnesses) {throw std::runtime_error("cannot write fixed-witness CSVs");}

  misses << "target_x_m,target_y_m,reachable_safe,exact_target_clearance_m\n" <<
    std::setprecision(17);

  witnesses << "target_x_m,target_y_m,waypoint,heading,intended_yaw_rad,xy_tolerance_m\n" <<
    std::setprecision(17);
  std::size_t seen = 0, calls = 0, nominal = 0;

  for (std::size_t ti = 0; ti < targets.size(); ++ti) {
    Point t = targets[ti].p;
    bool found = false;
    for (std::size_t wi = 0; wi < route.size() && !found;
      ++wi)
    {
      auto w = route[wi];
      Point p{w.x, w.y};
      if (dist(p, t) > 8.06) {
        continue;

      }
      for (std::size_t hi = 0; hi < sc::kScanOffsetsRad.size(); ++hi) {
        double h = w.yaw + sc::kScanOffsetsRad[hi];
        ++calls;
        if (!single_view_visible(g, p, h, t, 8)) {
          continue;

        }
        ++nominal;
        bool all = true;
        for (int pos = 0; pos < 9 && all; ++pos) {
          Point q = p;
          if (pos) {
            double a = (pos - 1) * sc::kPi / 4;
            q.x += w.position_tolerance_m * std::cos(a);

            q.y += w.position_tolerance_m * std::sin(a);

          }
          for (double e:{-sc::kMaximumHeadingErrorRad, 0., sc::kMaximumHeadingErrorRad}) {
            ++calls;
            if (!single_view_visible(g, q, h + e, t, 8)) {
              all = false;
              break;

            }
          }
        }
        if (all) {
          found = true;
          ++seen;

          witnesses << t.x << "," << t.y << "," << wi + 1 << "," << hi << "," << h << "," <<
            w.position_tolerance_m << "\n";
          break;

        }
      }
    }
    if (!found) {
      misses << t.x << "," << t.y << ",1," << g.exact_point_clearance(t) << "\n";

    }
    if (ti % 5000 == 4999) {
      std::cerr << "processed=" << ti + 1 << " witnessed=" << seen << " misses_so_far=" <<
        ti + 1 - seen << "\n";

    }
  }
  double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();

  std::cout << "waypoints=" << route.size() << " sampled_safe=" << targets.size() <<
    " witnessed=" << seen << " remaining=" << targets.size() - seen << " sampled_gap_area_m2=" <<
    (targets.size() - seen) * .0225 << " single_view_calls=" << calls << " nominal_candidates=" <<
    nominal << " wall_seconds=" << sec << "\n";

}
