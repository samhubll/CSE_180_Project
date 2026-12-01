// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#define JOINT_CELL_NO_MAIN
#include "joint-cell-proof.cpp"
int main(int argc, char **argv)
{
  if(argc != 4) {return 2;} int checks = 0;
  auto need = [&](bool good){if(!good) {throw std::runtime_error("math selfcheck");} checks++;};
  auto h = hull({{-1, -1, 0}, {-1, 1, 0}, {1, -1, 0}, {1, 1, 0}, {0, 0, 0}});
  need(h.size() == 4);
  need(inside_poly({0, 0, 0}, h));
  need(!inside_poly({2, 0, 0}, h));
  need(polygon_overlap(h, {{0, 0, 0}}));
  need(!polygon_overlap(h, {{2, 0, 0}}));
  need(polygon_overlap(h, {{-2, 0, 0}, {2, 0, 0}}));
  need(!polygon_overlap(h, {{-2, 2, 0}, {2, 2, 0}}));
  need(polygon_overlap(h, {{1, -2, 0}, {1, 2, 0}}));
  need(!polygon_overlap(h, {{1.001, -2, 0}, {1.001, 2, 0}}));
  need(polygon_overlap(h, {{-.1, -.1, 0}, {.1, -.1, 0}, {0, .1, 0}}));
  output_directory = argv[3];
  std::filesystem::create_directories(output_directory);
  load_geometry(argv[1]);
  for(auto & p:projected) {
    polys.push_back({p.points, bounds(p.points)});
  }
  load_views();
  std::ifstream in(argv[2]);
  std::string line;
  std::getline(in, line);
  int cells = 0;
  size_t samples = 0;
  for(; std::getline(in, line); ) {
    std::istringstream ss(line);
    std::string a, b, c;
    std::getline(ss, a, ',');
    std::getline(ss, b, ',');
    std::getline(ss, c, ',');
    if(c != "1") {
      continue;
    }
    V target{std::stod(a), std::stod(b), 0};
    int vi = visible_cell(target, .015);
    if(vi < 0) {
      continue;
    }
    cells++;
    auto & v = views[vi];
    auto points = v.disk;
    for(double dx:{-.015, .015}) {
      for(double dy:{-.015, .015}) {
        points.push_back({target.x + dx, target.y + dy, 0});
      }
    }
    auto fan = hull(points);
    for(int pos = -1; pos < 16; pos++) {
      double bx = v.x, by = v.y;
      if(pos >= 0) {
        bx += v.gate * cos(2 * pi * pos / 16);
        by += v.gate * sin(2 * pi * pos / 16);
      }
      for(int yi = 0; yi <= 40; yi++) {
        double yaw = v.yaw + sc::kMaximumHeadingErrorRad * (yi - 20) / 20;
        V cam{bx - .0596 * cos(yaw), by - .0596 * sin(yaw), 0};
        if(!inside_poly(cam, fan)) {
          throw std::runtime_error("actual camera outside certified fan");
        }
        for(double dx:{-.015, 0., .015}) {
          for(double dy:{-.015, 0., .015}) {
            double x = target.x + dx - cam.x, y = target.y + dy - cam.y, r = std::hypot(x, y),
              d = x * cos(yaw) + y * sin(yaw), l = x * sin(yaw) - y * cos(yaw);
            if(r < sc::kMinimumUsableRangeM - 1e-10 || r > sc::kUsableRangeM + 1e-10 ||
              d < sc::kMinimumUsableOpticalDepthM - 1e-10 || std::abs(std::atan2(l,
              d)) > sc::kHorizontalFovRad / 2 + 1e-10)
            {
              throw std::runtime_error("frustum bound violated");
            }
            samples++;
          }
        }
      }
    }
  }
  json j = {{"synthetic_polygon_checks", checks}, {"actual_certified_cells_sampled", cells},
    {"pose_target_frustum_samples", samples}, {"all_samples_pass", true},
    {"note",
      "Numerical sampling corroborates analytic bounds, not a replacement for the interval proof or scene/recognition validation"}};
  std::ofstream(output_directory + "/math-checks.json") << j.dump(2) << '\n';
  std::cout << j.dump(2) << '\n';
}
