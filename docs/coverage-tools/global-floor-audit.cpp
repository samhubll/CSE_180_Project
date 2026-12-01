// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline all-known-free whole-cell audit; no point-center-to-area inference.
#define JOINT_CELL_NO_MAIN
#include "joint-cell-proof.cpp"
#include <unordered_set>
std::string token(std::istream & in)
{
  std::string t;for(;; ) {
    in >> std::ws;if(in.peek() == '#') {
      std::getline(in, t);continue;
    }
    in >> t;return t;
  }
}
int main(int argc, char **argv)
{
  if(argc != 6) {
    std::cerr << "audit SCENE MAP GAPS OUTDIR LIMIT\n";return 2;
  }
  auto start = std::chrono::steady_clock::now();output_directory = argv[4];
  std::filesystem::create_directories(output_directory);load_geometry(argv[1]);
  for(auto & p:projected) {
    polys.push_back({p.points, bounds(p.points)});
  }
  load_views();std::ifstream map(argv[2], std::ios::binary);if(token(map) != "P5") {
    return 2;
  }
  int width = std::stoi(token(map)), height = std::stoi(token(map));
  if(token(map) != "255" || width != 1006 || height != 1674) {
    return 2;
  }
  map.get();std::vector<unsigned char> pixels(width * height);
  map.read(reinterpret_cast<char *>(pixels.data()), pixels.size());if(!map) {
    return 2;
  }
  std::unordered_set<int> oldmiss;std::ifstream gaps(argv[3]);std::string line;
  std::getline(gaps, line);while(std::getline(gaps, line)) {
    std::istringstream s(line);std::string a, b;std::getline(s, a, ',');std::getline(s, b, ',');
    int col = std::floor((std::stod(a) + 15.1) / .03),
      row = height - 1 - std::floor((std::stod(b) + 25) / .03);oldmiss.insert(row * width + col);
  }
  size_t limit = std::stoul(argv[5]), seen = 0, visible = 0, prior = 0, priorvisible = 0,
    failed = 0, priorfailed = 0;std::ofstream out(output_directory + "/unproved.csv");
  out << "x_m,y_m,prior_nominal_visible\n" << std::setprecision(17);for(int row = 0; row < height;
    row++)
  {
    for(int col = 0; col < width; col++) {
      int index = row * width + col;if(pixels[index] <= 229) {
        continue;
      }
      V center{-15.1 + (col + .5) * .03, -25 + (height - row - .5) * .03, 0};
      bool before = oldmiss.count(index) == 0;int vi = visible_cell(center, .015);seen++;
      prior += before;if(vi >= 0) {
        visible++;priorvisible += before;
      } else {
        failed++;priorfailed += before;out << center.x << ',' << center.y << ',' << before << '\n';
      } if(seen % 100000 == 0) {
        std::cerr << "seen=" << seen << " prior_unproved=" << priorfailed << " seconds=" <<
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << '\n';
      }
      if(limit > 0 && seen >= limit) {
        goto done;
      }
    }
  }
done: json j = {{"scope",
    "Conservative fixed-source continuous whole-native-cell visibility under frozen source xy/yaw gates; no recognition claim"},
    {"stops", sc::warehouse_waypoints().size()}, {"tested_knownfree_cells", seen},
    {"continuous_fan_visible_cells", visible}, {"unproved_cells", failed},
    {"prior_nominal_visible_cells_tested", prior},
    {"prior_nominal_visible_cells_certified", priorvisible},
    {"prior_nominal_visible_cells_unproved", priorfailed},
    {"sampled_unproved_area_upper_bound_m2", failed *.0009}, {"full_coverage", false},
    {"E7_pass_claimed", false},
    {"wall_seconds",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()}};
  std::ofstream(output_directory + "/summary.json") << j.dump(2) << '\n';
  std::cout << j.dump(2) << '\n';
}
