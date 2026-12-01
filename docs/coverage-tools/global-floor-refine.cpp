// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline tighter camera-origin envelope at unchanged production gates.
#define JOINT_CELL_NO_MAIN
#include "global-cell-envelope.hpp"
int main(int argc, char **argv)
{
  if(argc != 4) {
    return 2;
  }
  output_directory = argv[3];std::filesystem::create_directories(output_directory);
  load_geometry(argv[1]);for(auto & p:projected) {
    polys.push_back({p.points, bounds(p.points)});
  }
  load_refined_views();std::ifstream in(argv[2]);std::string line;std::getline(in, line);
  std::ofstream out(output_directory + "/unproved.csv");
  out << "x_m,y_m,prior_nominal_visible\n" << std::setprecision(17);
  size_t tested = 0, certified = 0;while(std::getline(in, line)) {
    std::istringstream ss(line);std::string a, b, c;std::getline(ss, a, ',');
    std::getline(ss, b, ',');std::getline(ss, c, ',');V root{std::stod(a), std::stod(b), 0};
    tested++;if(refined_visible_cell(root, .015) >= 0) {
      certified++;
    } else {
      out << line << '\n';
    }
  }
  json j = {{"tested_old_unproved_cells", tested}, {"extra_continuous_certificates", certified},
    {"remaining_unproved_cells", tested - certified}, {"route_unchanged", true},
    {"full_coverage", false}, {"E7_pass_claimed", false}};
  std::ofstream(output_directory + "/summary.json") << j.dump(2) << '\n';
  std::cout << j.dump(2) << '\n';
}
