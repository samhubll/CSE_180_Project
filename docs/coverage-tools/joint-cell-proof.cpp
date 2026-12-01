// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline validation only: source-model body collision OR continuous 2D LOS.
#define main retained_body_occupancy_main
#include "body-occupancy.cpp"
#undef main
#include "search/coverage_plan.hpp"
#include <chrono>
namespace sc = search_coverage;
constexpr double tol = 1e-9;
struct Aabb{double lx = 1e99, hx = -1e99, ly = 1e99, hy = -1e99;};
Aabb bounds(const std::vector<V> & p)
{
  Aabb b;
  for(V v:p) {
    b.lx = std::min(b.lx, v.x);
    b.hx = std::max(b.hx, v.x);
    b.ly = std::min(b.ly, v.y);
    b.hy = std::max(b.hy, v.y);
  }
  return b;
}
bool overlap(Aabb a, Aabb b)
{
  return a.lx <= b.hx + tol && b.lx <= a.hx + tol && a.ly <= b.hy + tol && b.ly <= a.hy + tol;
}
struct Poly{std::vector<V> points;Aabb aabb;};
std::vector<Poly> polys;
std::vector<V> hull(std::vector<V> p)
{
  std::sort(p.begin(), p.end(), [](V a, V b){
      return a.x < b.x || (a.x == b.x && a.y < b.y);
                                                                                                                 });
  std::vector<V> h;
  for(int pass = 0; pass < 2; pass++) {
    auto start = h.size();
    for(V v:p) {
      while(h.size() >= start + 2 && cross2(h[h.size() - 2], h.back(), v) <= 0) {
        h.pop_back();
      }
      h.push_back(v);
    }
    h.pop_back();
    std::reverse(p.begin(), p.end());
  }
  return h;
}
bool polygon_overlap(const std::vector<V> & a, const std::vector<V> & b)
{
  for(const auto *source:{&a, &b}) {
    for(size_t i = 0; i < source->size(); i++) {
      V e = (*source)[(i + 1) % source->size()] - (*source)[i];
      V n{-e.y, e.x, 0};
      double norm = std::hypot(n.x, n.y);
      if(norm < 1e-14) {
        continue;
      }
      n = n * (1 / norm);
      double alo = 1e99, ahi = -1e99, blo = 1e99, bhi = -1e99;
      for(V v:a) {
        double p = dot(v, n);
        alo = std::min(alo, p);
        ahi = std::max(ahi, p);
      }
      for(V v:b) {
        double p = dot(v, n);
        blo = std::min(blo, p);
        bhi = std::max(bhi, p);
      }
      if(ahi < blo - tol || bhi < alo - tol) {
        return false;
      }
    }
  }
  return true;
}
bool inside_poly(V p, const std::vector<V> & poly)
{
  bool pos = false, neg = false;
  for(size_t i = 0; i < poly.size(); i++) {
    double c = cross2(poly[i], poly[(i + 1) % poly.size()], p);
    pos = pos || c > tol;
    neg = neg || c < -tol;
  }
  return !(pos && neg);
}
bool clear_fan(const std::vector<V> & fan)
{
  Aabb a = bounds(fan);
  for(auto & p:polys) {
    if(overlap(a, p.aabb) && polygon_overlap(fan, p.points)) {
      return false;
    }
  }
  for(auto & s:solids) {
    if(s.type != "cylinder" || s.tf.p.z + s.length / 2 < .02 || s.tf.p.z - s.length / 2 > 1.8) {
      continue;
    }
    if(std::abs(s.tf.r[2][2] - 1) > 1e-10) {
      throw std::runtime_error("tilted cylinder");
    }
    if(s.tf.p.x + s.radius < a.lx || s.tf.p.x - s.radius > a.hx || s.tf.p.y + s.radius < a.ly ||
      s.tf.p.y - s.radius > a.hy)
    {
      continue;
    }
    if(inside_poly(s.tf.p, fan)) {
      return false;
    }
    for(size_t i = 0; i < fan.size(); i++) {
      if(segmentdistance(s.tf.p, fan[i], fan[(i + 1) % fan.size()]) <= s.radius + tol) {
        return false;
      }
    }
  }
  return true;
}
struct View{double x, y, yaw, gate;V cam;double camradius;std::vector<V> disk;int wi, hi;};
std::vector<View> views;
void load_views()
{
  for(size_t wi = 0; wi < sc::warehouse_waypoints().size(); wi++) {
    auto w = sc::warehouse_waypoints()[wi];
    for(int hi = 0; hi < 8; hi++) {
      View v;
      v.x = w.x;
      v.y = w.y;
      v.yaw = w.yaw + sc::kScanOffsetsRad[hi];
      v.gate = w.position_tolerance_m;
      v.wi = wi;
      v.hi = hi;
      v.cam = {w.x - .0596 * cos(v.yaw), w.y - .0596 * sin(v.yaw), 0};
      v.camradius = v.gate + 2 * .0596 * sin(sc::kMaximumHeadingErrorRad / 2);
      double r = v.camradius / cos(pi / 128);
      for(int k = 0; k < 128; k++) {
        double a = 2 * pi * k / 128;
        v.disk.push_back({v.cam.x + r * cos(a), v.cam.y + r * sin(a), 0});
      }
      views.push_back(v);
    }
  }
}
int visible_cell(V center, double half)
{
  double targetr = sqrt(2) * half;
  for(size_t vi = 0; vi < views.size(); vi++) {
    auto & v = views[vi];
    double dx = center.x - v.x, dy = center.y - v.y, base_r = std::hypot(dx, dy),
      camera_r = std::hypot(center.x - v.cam.x, center.y - v.cam.y), totalr = v.camradius + targetr;
    if(camera_r - totalr < sc::kMinimumUsableRangeM || camera_r + totalr > sc::kUsableRangeM) {
      continue;
    }
    double angle = std::abs(sc::wrap_angle(std::atan2(dy, dx) - v.yaw));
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
std::vector<Tri> nearby(V center, const Body & b)
{
  std::vector<Tri> a;
  double radius = b.r + .03;
  for(auto & t:fixed_tris) {
    double lx = std::min({t.a.x, t.b.x, t.c.x}), hx = std::max({t.a.x, t.b.x, t.c.x}),
      ly = std::min({t.a.y, t.b.y, t.c.y}), hy = std::max({t.a.y, t.b.y, t.c.y}),
      lz = std::min({t.a.z, t.b.z, t.c.z}), hz = std::max({t.a.z, t.b.z, t.c.z});
    if(hx < center.x - radius || lx > center.x + radius || hy < center.y - radius ||
      ly > center.y + radius || lz > 1.786 || hz < 0)
    {
      continue;
    }
    a.push_back(t);
  }
  return a;
}
bool body_invalid(V root, double half, const Body & b, const std::vector<Tri> & near)
{
  double radius = sqrt(2) * half, margin = b.r * pi / 360 + radius + 1e-7;
  int disagreements = 0;
  for(double height:{.8, .1, 1.5, .02, .3, .5, 1., 1.7}) {
    V q{0, 0, height};
    bool interior = true;
    for(auto & p:b.planes) {
      interior = interior && dot(p.n, q) < p.d - radius - 1e-6;
    }
    if(interior && !contains({root.x, root.y, height}, disagreements).empty()) {
      if(disagreements) {
        throw std::runtime_error("rays disagree");
      }
      return true;
    }
  }
  for(int deg = 0; deg < 360; deg++) {
    bool witnessed = false;
    for(auto & t:near) {
      if(triangle_witness(t, b, root, deg * pi / 180, margin)) {
        witnessed = true;
        break;
      }
    }
    if(!witnessed) {
      return false;
    }
  }
  return true;
}
void leaf(
  std::ofstream & out, const Body & body, const char *state, V center, double half,
  int depth, int vi = -1)
{
  out << body.name << ',' << state << ',' << center.x << ',' << center.y << ',' << half << ',' <<
    4 * half * half << ',' << depth << ',' << (vi < 0 ? 0 : views[vi].wi + 1) << ',' << (vi <
  0 ? -1 : views[vi].hi) << '\n';
}
struct Totals{double visible = 0, invalid = 0, unresolved = 0;
  int leaves = 0, visible_leaves = 0, invalid_leaves = 0, unresolved_leaves = 0;
};
void solve(
  V center, double half, int depth, int maxdepth, const Body & b,
  const std::vector<Tri> & near, Totals & t, std::ofstream & out)
{
  double area = 4 * half * half;
  int witness = visible_cell(center, half);
  if(witness >= 0) {
    t.visible += area;
    t.visible_leaves++;
    t.leaves++;
    leaf(out, b, "visible", center, half, depth, witness);
    return;
  }
  if(body_invalid(center, half, b, near)) {
    t.invalid += area;
    t.invalid_leaves++;
    t.leaves++;
    leaf(out, b, "body_collision", center, half, depth);
    return;
  }
  if(depth == maxdepth) {
    t.unresolved += area;
    t.unresolved_leaves++;
    t.leaves++;
    leaf(out, b, "unresolved", center, half, depth);
    return;
  }
  for(double dx:{-half / 2, half / 2}) {
    for(double dy:{-half / 2, half / 2}) {
      solve({center.x + dx, center.y + dy, 0}, half / 2, depth + 1, maxdepth, b, near, t, out);
    }
  }
}
#ifndef JOINT_CELL_NO_MAIN
int main(int argc, char **argv)
{
  if(argc != 6) {
    std::cerr << "joint SCENE BODIES CLASSIFICATION OUTDIR MAXDEPTH\n";
    return 2;
  }
  output_directory = argv[4];
  std::filesystem::create_directories(output_directory);
  int maxdepth = std::stoi(argv[5]);
  if(maxdepth < 0 || maxdepth > 10) {return 2;} auto start = std::chrono::steady_clock::now();
  load_geometry(argv[1]);
  for(auto & p:projected) {
    polys.push_back({p.points, bounds(p.points)});
  }
  fixed_tris = tris;
  for(auto & s:solids) {
    if(s.type == "box") {
      append_box(s);
    } else {
      append_cylinder(s);
    }
  }
  load_views();
  std::ifstream f(argv[2]);
  json fixture;
  f >> fixture;
  auto bodies = source_bodies(fixture);
  std::ifstream csv(argv[3]);
  std::string line;
  std::getline(csv, line);
  std::vector<std::string> header;
  {std::istringstream hs(line);
    std::string field;
    while(std::getline(hs, field, ',')) {
      header.push_back(field);
    }
  } std::vector<std::vector<std::string>> rows;
  while(std::getline(csv, line)) {
    std::istringstream ss(line);
    std::string s;
    std::vector<std::string> a;
    while(std::getline(ss, s, ',')) {
      a.push_back(s);
    }
    rows.push_back(a);
  }
  std::ofstream out(output_directory + "/leaves.csv");
  out << "body,state,center_x_m,center_y_m,half_side_m,area_m2,depth,waypoint,heading\n" <<
    std::setprecision(17);
  json result = {{"maxdepth", maxdepth}, {"source_route_stops", sc::warehouse_waypoints().size()},
    {"body_fixture", fixture},
    {"continuous_target_and_pose_model", true}, {"full_coverage", false},
    {"E7_pass_claimed", false}, {"source_body_scope_only", true}, {"results", json::array()}};
  for(size_t bi = 0; bi < bodies.size(); bi++) {
    auto & b = bodies[bi];
    auto column = std::find(header.begin(), header.end(), b.name + "_whole_cell_collision");
    if(column == header.end()) {
      throw std::runtime_error("missing body classification column");
    }
    size_t ci = column - header.begin();
    Totals totals;
    int selected = 0;
    for(auto & a:rows) {
      if(a[2] != "1" || a.at(ci) == "1") {
        continue;
      }
      V root{std::stod(a[0]), std::stod(a[1]), 0};
      if(!std::isfinite(root.x) || !std::isfinite(root.y)) {
        throw std::runtime_error("nonfinite root");
      }
      selected++;
      auto near = nearby(root, b);
      solve(root, .015, 0, maxdepth, b, near, totals, out);
    }
    result["results"].push_back({{"body", b.name}, {"initial_internal_cells", selected},
        {"initial_area_m2", selected * .0009}, {"visible_area_m2", totals.visible},
        {"collision_invalid_area_m2", totals.invalid}, {"unresolved_area_m2", totals.unresolved},
        {"leaves", totals.leaves}, {"visible_leaves", totals.visible_leaves},
        {"collision_invalid_leaves", totals.invalid_leaves},
        {"unresolved_leaves", totals.unresolved_leaves}});
    std::cerr << b.name << " selected=" << selected << " unresolved=" << totals.unresolved << "\n";
  }
  result["wall_seconds"] = std::chrono::duration<double>(std::chrono::steady_clock::now() -
    start).count();
  std::ofstream(output_directory + "/summary.json") << result.dump(2) << '\n';
  std::cout << result.dump(2) << '\n';
}

#endif
