// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline map-point analysis only; geometry targets are not person placements.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)
int main(int argc, char ** argv)
{
  const std::string map_path = argc >
    1 ? argv[1] : "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";

  const std::string output_prefix = argc > 2 ? argv[2] : "/tmp/coverage-proof";

  Grid grid(map_path);
  auto comp = grid.connected({2.12, -21.3}, .45);
  std::vector<FloorPoint> floor;

  for (int y = 2; y < grid.height; y += 5) {
    for (int x = 2; x < grid.width; x += 5) {
      int i = y * grid.width + x;
      if (comp[i]) {
        floor.push_back({grid.point(i), i, true});

      }
    }
  }
  std::map<int, std::vector<int>> failed;
  int scenario = 0;

  for (int pos = 0; pos < 9; ++pos) {
    for (double e:{-sc::kMaximumHeadingErrorRad, 0., sc::kMaximumHeadingErrorRad}) {
      std::vector<bool> covered(floor.size());
      double a = pos ? (pos - 1) * sc::kPi / 4 : 0;

      for (auto w:sc::warehouse_waypoints()) {
        Point p{w.x, w.y};
        if (pos) {
          p.x += w.position_tolerance_m * std::cos(a);
          p.y += w.position_tolerance_m * std::sin(a);

        }
        for (std::size_t f = 0; f < floor.size(); ++f) {
          if (!covered[f] && view_visible(grid, p, w.yaw + e, floor[f].p, 8)) {
            covered[f] = true;

          }
        }
      }
      int n = 0;
      for (std::size_t f = 0; f < floor.size(); ++f) {
        if (!covered[f]) {
          ++n;
          failed[floor[f].index].push_back(scenario);

        }
      }
      std::cout << "scenario=" << scenario++ << " pos=" << pos << " yaw=" << e << " missed=" << n <<
        "\n";

    }
  }
  std::ofstream out(output_prefix + "-counterexamples.csv");
  if (!out) {throw std::runtime_error("cannot write counterexample CSV");}

  out << "index,x_m,y_m,failed_scenarios,exact_clearance_m\n" << std::setprecision(15);

  for (auto q:failed) {
    Point p = grid.point(q.first);

    out << q.first << "," << p.x << "," << p.y << "," << q.second.size() << "," <<
      grid.exact_point_clearance(p) << "\n";

  }
  std::cout << "unique_safe_counterexamples=" << failed.size() << "\n";

}
