// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline fixed-map route details. No simulator, person data or ROS input.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::cerr << "Usage: route_details MAP.pgm EXISTING_OUTPUT_DIRECTORY\n";
    return 2;
  }
  Grid grid(argv[1]);
  const auto component = grid.connected({2.12, -21.3}, 0.45);
  const auto & route = sc::warehouse_waypoints();
  // The nominal seed orders the offline route; production records actual home.
  std::vector<Point> points{{2.12, -21.3}};
  std::ofstream goals(std::string(argv[2]) + "/goal-disks.csv");
  if (!goals) {throw std::runtime_error("Cannot create goal-disk evidence");}
  goals << "waypoint,x_m,y_m,position_tolerance_m,conservative_nominal_m,"
    "exact_nominal_m,whole_disk_exact_lower_bound_m\n" << std::setprecision(15);
  double minimum = 1e99;
  int tight = 0, ordinary = 0, critical = 0;
  for (std::size_t i = 0; i < route.size(); ++i) {
    const auto & waypoint = route[i];
    const Point point{waypoint.x, waypoint.y};
    points.push_back(point);
    const double exact = grid.exact_point_clearance(point);
    minimum = std::min(minimum, grid.point_clearance(point));
    tight += waypoint.position_tolerance_m == 0.05;
    ordinary += waypoint.position_tolerance_m == 0.25;
    critical += waypoint.position_tolerance_m == 0.03;
    goals << i + 1 << ',' << waypoint.x << ',' << waypoint.y << ',' <<
      waypoint.position_tolerance_m << ',' << grid.point_clearance(point) << ',' <<
      exact << ',' << exact - waypoint.position_tolerance_m << '\n';
  }
  const auto distances = path_distances(grid, component, points);
  double before_return = 0;
  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    before_return += distances[i][i + 1];
  }
  const Json result = {
    {"waypoints", route.size()}, {"tight_0_05", tight}, {"ordinary_0_25", ordinary},
    {"critical_0_03", critical}, {"minimum_conservative_nominal_m", minimum},
    {"four_connected_travel_before_return_m", before_return},
    {"nominal_seed_return_m", distances.back().front()},
    {"total_nominal_grid_travel_m", before_return + distances.back().front()},
    {"source_is_geometry_only", true}};
  std::ofstream details(std::string(argv[2]) + "/details.json");
  if (!details) {throw std::runtime_error("Cannot create route-detail evidence");}
  details << result.dump(2) << '\n';
  std::cout << result.dump(2) << '\n';
  return 0;
}
