// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline map-point analysis only; geometry targets are not person placements.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)
bool robust(const Grid & g, Point p, double yaw, double tol, Point t, int & chosen)
{
  for (std::size_t h = 0; h < sc::kScanOffsetsRad.size(); ++h) {
    bool all = true;
    for (int pos = 0; pos < 9 && all; ++pos) {
      Point q = p;
      if (pos) {
        double a = (pos - 1) * sc::kPi / 4;
        q.x += tol * std::cos(a);
        q.y += tol * std::sin(a);

      }
      for (double e:{-sc::kMaximumHeadingErrorRad, 0., sc::kMaximumHeadingErrorRad}) {
        if (!single_view_visible(g, q, yaw + sc::kScanOffsetsRad[h] + e, t, 8)) {
          all = false;
          break;

        }
      }
    }
    if (all) {
      chosen = h;
      return true;

    }
  }
  return false;

}
int main(int argc, char ** argv)
{
  const std::string map_path = argc >
    1 ? argv[1] : "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";

  const std::string output_prefix = argc > 2 ? argv[2] : "/tmp/coverage-proof";

  Grid g(map_path);
  std::vector<Point> targets;

  std::ifstream input(argc >
    3 ? argv[3] : "docs/assets/coverage-safe-counterexamples-baseline70.csv");
  if (!input) {throw std::runtime_error("cannot read target counterexamples");}
  std::string row;

  std::getline(input, row);
  while (std::getline(input, row)) {
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream f(row);
    int i;
    Point p;

    if (!(f >> i >> p.x >> p.y)) {throw std::runtime_error("invalid target row");}
    targets.push_back(p);

  }
  if (targets.empty()) {throw std::runtime_error("no target counterexamples");}
  double best = 1e9;
  sc::Waypoint chosen{};
  int count = 0;

  const auto last = sc::warehouse_waypoints().back();
  Point home{2.12, -21.3};

  for (double y = -20.7; y <= -18; y += .15) {
    for (double x = 1.8; x <= 3.9; x += .15) {
      for (double yaw:{0., sc::kPi / 8}) {
        Point p{x, y};
        if (g.point_clearance(p) < .70) {
          continue;

        }
        bool all = true;
        for (auto t:targets) {
          int h;
          if (!robust(g, p, yaw, .25, t, h)) {
            all = false;
            break;

          }
        }
        if (all) {
          ++count;

          double detour = dist({last.x, last.y}, p) + dist(p, home) - dist({last.x, last.y}, home);

          if (detour < best) {
            best = detour;
            chosen = {x, y, yaw, .25};

          }
        }
      }
    }
  }
  if (!count) {throw std::runtime_error("no candidate passes all target probes");}
  std::cout << std::setprecision(15) << "all_target_robust_candidates=" << count << " best={" <<
    chosen.x << "," << chosen.y << "," << chosen.yaw << ",.25} clearance=" <<
    g.point_clearance({chosen.x, chosen.y}) << " exact=" << g.exact_point_clearance({chosen.x,
      chosen.y}) << " end_detour=" << best << "\n";

  std::ofstream out(output_prefix + "-probes.csv");
  if (!out) {throw std::runtime_error("cannot write southern probe CSV");}

  out
                                                                                                                                                                        <<
    "target_x_m,target_y_m,intended_heading_rad,position_probe,yaw_error_rad,x_m,y_m,visible,exact_base_clearance_m\n"
                                                                                                                                                                        <<
    std::setprecision(15);
  for (auto t:targets) {
    int h = -1;
    bool good = robust(g, {chosen.x, chosen.y}, chosen.yaw, .25, t, h);
    if (!good) {
      continue;

    }
    for (int pos = 0; pos < 9; ++pos) {
      Point q{chosen.x, chosen.y};
      if (pos) {
        double a = (pos - 1) * sc::kPi / 4;
        q.x += .25 * std::cos(a);
        q.y += .25 * std::sin(a);

      }
      for (double e:{-sc::kMaximumHeadingErrorRad, 0., sc::kMaximumHeadingErrorRad}) {
        out << t.x << "," << t.y << "," << chosen.yaw + sc::kScanOffsetsRad[h] << "," << pos <<
          "," << e << "," << q.x << "," << q.y << "," << single_view_visible(g, q,
          chosen.yaw + sc::kScanOffsetsRad[h] + e, t,
          8) << "," << g.exact_point_clearance(q) << "\n";

      }
    }
  }
}
