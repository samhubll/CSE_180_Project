// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline map-point analysis only; geometry targets are not person placements.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)
struct V{double x, y;};

double cross(V a, V b, V c)
{
  return(b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
std::vector<V> hull(std::vector<V> ps)
{
  std::sort(ps.begin(), ps.end(), [](V a, V b){
      return a.x < b.x || (a.x == b.x && a.y < b.y);
                                                                                                                                                                                              });

  std::vector<V> h;
  for (auto p:ps) {
    while (h.size() > 1 && cross(h[h.size() - 2], h.back(), p) <= 0) {
      h.pop_back();

    }
    h.push_back(p);

  }
  auto n = h.size();
  for (int i = static_cast<int>(ps.size()) - 2; i >= 0; --i) {
    auto p = ps[i];
    while (h.size() > n && cross(h[h.size() - 2], h.back(), p) <= 0) {
      h.pop_back();

    }
    h.push_back(p);

  }
  h.pop_back();
  return h;

}
bool overlaps(const std::vector<V> & p, double x0, double y0, double x1, double y1)
{
  std::vector<V> q{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
  std::vector<V> axes{{1, 0}, {0, 1}};

  for (std::size_t i = 0;
    i < p.size(); ++i)
  {
    auto a = p[i], b = p[(i + 1) % p.size()];
    axes.push_back({-(b.y - a.y), b.x - a.x});

  }
  for (auto a:axes) {
    double pl = 1e99, ph = -1e99, ql = 1e99, qh = -1e99;
    for (auto b:p) {
      double z = a.x * b.x + a.y * b.y;
      pl = std::min(pl, z);
      ph = std::max(ph, z);

    }
    for (auto b:q) {
      double z = a.x * b.x + a.y * b.y;
      ql = std::min(ql, z);
      qh = std::max(qh, z);

    }
    if (ph < ql - 1e-12 || qh < pl - 1e-12) {
      return false;

    }
  }
  return true;

}
double mintrig(double lo, double hi, bool sine)
{
  double m = std::min(sine ? std::sin(lo) : std::cos(lo), sine ? std::sin(hi) : std::cos(hi));

  double phase = sine ? -sc::kPi / 2 : sc::kPi;
  for (int k = -4; k <= 4; ++k) {
    if (phase + 2 * k * sc::kPi >= lo && phase + 2 * k * sc::kPi <= hi) {
      m = -1;

    }
  }
  return m;

}
double maxcos(double lo, double hi)
{
  double m = std::max(std::cos(lo), std::cos(hi));
  for (int k = -4; k <= 4; ++k) {
    if (2 * k * sc::kPi >= lo && 2 * k * sc::kPi <= hi) {
      m = 1;

    }
  }
  return m;

}
int main(int argc, char ** argv)
{
  const std::string map_path = argc >
    1 ? argv[1] : "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm";

  const std::string output_prefix = argc > 2 ? argv[2] : "/tmp/coverage-proof";

  Grid g(map_path);
  Point p{1.95, -20.7};

  double r = .25, d = .0596, E = sc::kMaximumHeadingErrorRad, H = sc::kHorizontalFovRad / 2;

  std::ifstream input(argc > 3 ? argv[3] : "docs/assets/coverage-safe-counterexample-probes.csv");
  if (!input) {throw std::runtime_error("cannot read southern probe CSV");}

  std::string line;
  std::getline(input, line);
  std::map<std::pair<double, double>, double> targets;

  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream f(line);
    double x, y, h;

    if (!(f >> x >> y >> h)) {throw std::runtime_error("invalid southern probe row");}
    targets[{x, y}] = h;

  }
  if (targets.empty()) {throw std::runtime_error("no southern certificate targets");}
  std::ofstream out(output_prefix + "-bounds.csv");
  if (!out) {throw std::runtime_error("cannot write southern bounds CSV");}

  out
                                                                                                                                                                                                                                                                    <<
    "target_x_m,target_y_m,intended_heading_rad,radial_lower_bound_m,radial_upper_bound_m,optical_lower_bound_m,fov_halfplane_lower_bound_m,opaque_cells_intersecting_camera_fan,certified_map_point_visibility\n"
                                                                                                                                                                                                                                                                    <<
    std::setprecision(15);
  int passed = 0;
  for (auto q:targets) {
    Point t{q.first.first, q.first.second};

    double h = q.second, beta = std::atan2(t.y - p.y, t.x - p.x), B = dist(p, t);

    double a = sc::wrap_angle(h - beta), cmin = mintrig(a - E, a + E, false),
      cmax = maxcos(a - E, a + E);

    double near = std::sqrt(B * B + d * d + 2 * B * d * cmin) - r,
      far = std::sqrt(B * B + d * d + 2 * B * d * cmax) + r, opt = B * cmin + d - r;

    double diff = sc::wrap_angle(beta - h);

    double plane = std::min(B * mintrig(H - diff - E, H - diff + E, true) + d * std::sin(H) - r,
      B * mintrig(H + diff - E, H + diff + E, true) + d * std::sin(H) - r);
    double R = r + d;

    auto poly = hull({{p.x - R, p.y - R}, {p.x + R, p.y - R}, {p.x + R, p.y + R},
          {p.x - R, p.y + R}, {t.x, t.y}});

    double xmin = 1e99, xmax = -1e99, ymin = 1e99, ymax = -1e99;
    for (auto v:poly) {
      xmin = std::min(xmin, v.x);
      xmax = std::max(xmax, v.x);
      ymin = std::min(ymin, v.y);

      ymax = std::max(ymax, v.y);

    }
    int bad = 0;
    for (int iy = 0; iy < g.height; ++iy) {
      double y0 = g.origin_y + (g.height - iy - 1) * g.resolution, y1 = y0 + g.resolution;

      if (y1 < ymin || y0 > ymax) {
        continue;

      }
      for (int ix = 0; ix < g.width; ++ix) {
        double x0 = g.origin_x + ix * g.resolution, x1 = x0 + g.resolution;

        if (x1 < xmin || x0 > xmax || g.free(ix, iy)) {
          continue;

        }
        if (overlaps(poly, x0, y0, x1, y1)) {
          ++bad;

        }
      }
    }
    bool good = near >= 2.7 && far <= 8 && opt >= 2.611 && plane >= 0 && bad == 0;
    passed += good;

    out << t.x << "," << t.y << "," << h << "," << near << "," << far << "," << opt << "," <<
      plane << "," << bad << "," << good << "\n";

  }
  std::cout << "continuous_pose_disk_and_yaw_certified_targets=" << passed << "/" <<
    targets.size() << " exact_pose_disk_clearance_lower_bound=" << g.exact_point_clearance(p) - r <<
    "\n";
  return passed == static_cast<int>(targets.size()) ? 0 : 1;
}
