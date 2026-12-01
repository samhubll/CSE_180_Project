// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline conditional collision-surface visibility; never RGB/ROI evidence.
#define JOINT_CELL_NO_MAIN
#include "global-cell-envelope.hpp"
#include <libqhullcpp/Qhull.h>
#include <libqhullcpp/QhullFacetList.h>
#include <libqhullcpp/QhullHyperplane.h>
#include <unordered_map>
struct Domain {double camera_lo = .20, camera_hi = .30, target_lo = 1.05, target_hi = 1.30,
    tilt = 2 * pi / 180, patch_radius = 0;};
Domain domain;
struct TriBox{Tri tri;V lo, hi;};std::vector<TriBox> obstacles;
struct SpatialView{View nominal;std::vector<V> camera_xy;bool camera_inside = false;};std::vector<SpatialView> spaceviews;
std::vector<V> origin_polygon(const View & v, double extra)
{
  std::array<V, 128> normals;std::array<double, 128> b;for(int k = 0; k < 128; k++) {
    double a = 2 * pi * k / 128;normals[k] = {cos(a), sin(a), 0};
    double angle = std::abs(sc::wrap_angle(v.yaw - a));
    b[k] = v.x * cos(a) + v.y * sin(a) - .0596 * cos(std::min(pi,
      angle + sc::kMaximumHeadingErrorRad)) + v.gate + extra;
  }
  std::vector<V> p;for(int k = 0; k < 128; k++) {
    int j = (k + 1) % 128;V a = normals[k], c = normals[j];double det = a.x * c.y - a.y * c.x;
    p.push_back({(b[k] * c.y - a.y * b[j]) / det, (a.x * b[j] - b[k] * c.x) / det, 0});
  }
  return p;
}
Body enclosing_hull(const std::vector<V> & points)
{
  // Hull(C union T) encloses every camera-to-target segment. Recompute
  // outward facet offsets from all vertices, rather than trusting Qhull offsets.
  std::vector<double> a;for(V p:points) {
    a.push_back(p.x);a.push_back(p.y);a.push_back(p.z);
  }
  orgQhull::Qhull qh("conditional swept rays", 3, points.size(), a.data(), "Qt");Body body;
  body.vertices = points;std::set<std::array<int64_t, 3>> seen;auto facets = qh.facetList();
  for(auto f = facets.begin();
    f != facets.end(); ++f)
  {
    auto hp = (*f).hyperplane();V n{hp[0], hp[1], hp[2]};double norm = sqrt(dot(n, n));
    if(!std::isfinite(norm) || norm < 1e-10) {
      throw std::runtime_error("bad hull normal");
    }
    n = n * (1 / norm);
    std::array<int64_t, 3> key{llround(n.x * 1e9), llround(n.y * 1e9), llround(n.z * 1e9)};
    if(!seen.insert(key).second) {
      continue;
    }
    double bound = -1e99;for(V p:points) {
      bound = std::max(bound, dot(n, p));
    }
    body.planes.push_back({n, bound + 1e-8});
  }
  if(body.planes.size() < 4) {
    throw std::runtime_error("unbounded/degenerate hull");
  }
  for(V p:points) {
    for(auto & h:body.planes) {
      if(dot(h.n, p) > h.d) {
        throw std::runtime_error("hull excludes input vertex");
      }
    }
  }
  return body;
}
bool inside_outer_solid(V p)
{
  int disagree = 0;if(!contains(p, disagree).empty() || disagree) {
    return true;
  }
  for(auto & s:solids) {
    if(s.type == "cylinder") {
      Solid outer = s;outer.radius /= cos(pi / 144);if(insolid(p, outer)) {
        return true;
      }
    }
  }
  return false;
}
bool clear_volume(const std::vector<V> & points)
{
  V lo{1e99, 1e99, 1e99}, hi{-1e99, -1e99, -1e99};for(V p:points) {
    lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
    hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
  }
  Body h = enclosing_hull(points);for(auto & o:obstacles) {
    if(o.hi.x < lo.x - 1e-8 || o.lo.x > hi.x + 1e-8 || o.hi.y < lo.y - 1e-8 ||
      o.lo.y > hi.y + 1e-8 || o.hi.z < lo.z - 1e-8 || o.lo.z > hi.z + 1e-8)
    {
      continue;
    }
    if(triangle_witness(o.tri, h, {0, 0, 0}, 0, 0)) {
      return false;
    }
  }
  return true;
}
double min_sin(double lo, double hi)
{
  double r = std::min(sin(lo), sin(hi));
  if(ceil((lo + pi / 2) / (2 * pi)) <= floor((hi + pi / 2) / (2 * pi))) {
    r = -1;
  }
  return r;
}
double rotated_plane_min(double nominal, double normmax)
{
  if(nominal < 0) {
    return nominal;
  }
  return nominal * cos(domain.tilt) - sqrt(std::max(0.,
    normmax * normmax - nominal * nominal)) * sin(domain.tilt);
}
bool frustum(const View & v, V target, double half)
{
  // Keep the measured root annulus distinct from target-band image framing.
  // Circle and rotation inequalities bound every accepted pose continuously.
  double rr = sqrt(2) * half, lever = std::hypot(.0596, .24353),
    extra = 2 * lever * sin(domain.tilt / 2), S = v.gate + rr + extra;
  double dx = target.x - v.x, dy = target.y - v.y, r = std::hypot(dx, dy),
    gamma = sc::wrap_angle(atan2(dy, dx) - v.yaw), a = sc::kMaximumHeadingErrorRad,
    angle = std::abs(gamma);if(r <= S || angle + a >= pi / 2) {
    return false;
  }
  double rmin = sqrt(r * r + .0596 * .0596 + 2 * r * .0596 * cos(angle + a)) - S,
    rmax = sqrt(r * r + .0596 * .0596 + 2 * r * .0596 * cos(std::max(0., angle - a))) + S;
  if(rmin < sc::kMinimumUsableRangeM || rmax > sc::kUsableRangeM) {
    return false;
  }
  double axial = r * cos(angle + a) + .0596 - S, lateral = r * sin(angle + a) + S;
  double rootdepth = axial * cos(domain.tilt) - std::hypot(lateral,
    std::max(std::abs(domain.camera_lo), std::abs(domain.camera_hi))) * sin(domain.tilt);
  if(rootdepth < sc::kMinimumUsableOpticalDepthM) {
    return false;
  }
  double patch = domain.patch_radius, dzlo = domain.target_lo - domain.camera_hi,
    dzhi = domain.target_hi - domain.camera_lo,
    M = std::hypot(rmax + patch, std::max(std::abs(dzlo), std::abs(dzhi))),
    patchaxial = axial - patch;
  double patchdepth = patchaxial * cos(domain.tilt) - std::hypot(lateral + patch,
    std::max(std::abs(dzlo), std::abs(dzhi))) * sin(domain.tilt);if(patchdepth < .3) {
    return false;
  }
  for(double sign:{-1., 1.}) {
    double f = atan2(sign < 0 ? 160. : 159., 221.76500408);
    double m = r * min_sin(f + sign * gamma - a, f + sign * gamma + a) + .0596 * sin(f) - S - patch;
    if(rotated_plane_min(m, M) < 0) {
      return false;
    }
  }
  double top = atan2(120., 221.76500408), bottom = atan2(119., 221.76500408);
  if(rotated_plane_min(patchaxial * sin(top) - dzhi * cos(top), M) < 0) {
    return false;
  }
  if(rotated_plane_min(patchaxial * sin(bottom) + dzlo * cos(bottom), M) < 0) {
    return false;
  }
  return true;
}
std::vector<V> target_polygon(V center, double half)
{
  std::vector<V> p;if(domain.patch_radius == 0) {
    for(double x:{-half, half}) {
      for(double y:{-half, half}) {
        p.push_back({center.x + x, center.y + y, 0});
      }
    }
  } else {
    double r = domain.patch_radius / cos(pi / 32);for(int k = 0; k < 32; k++) {
      for(double x:{-half, half}) {
        for(double y:{-half, half}) {
          p.push_back({center.x + x + r * cos(2 * pi * k / 32),
              center.y + y + r * sin(2 * pi * k / 32), 0});
        }
      }
    }
    p = hull(p);
  } return p;
}
int visible3(V center, double half)
{
  for(size_t vi = 0; vi < spaceviews.size(); vi++) {
    auto & v = spaceviews[vi];if(v.camera_inside || !frustum(v.nominal, center, half)) {
      continue;
    }
    std::vector<V> p;for(V c:v.camera_xy) {
      for(double z:{domain.camera_lo, domain.camera_hi}) {
        c.z = z;p.push_back(c);
      }
    }
    for(V t:target_polygon(center, half)) {
      for(double z:{domain.target_lo, domain.target_hi}) {
        t.z = z;p.push_back(t);
      }
    }
    if(clear_volume(p)) {
      return vi;
    }
  }
  return -1;
}
void prepare(const char *scene)
{
  load_geometry(scene);fixed_tris = tris;for(auto & s:solids) {
    if(s.type == "box") {
      append_box(s);
    } else {
      Solid outer = s;outer.radius /= cos(pi / 144);append_cylinder(outer);
    }
  }
  for(auto & t:fixed_tris) {
    obstacles.push_back({t,
        {std::min({t.a.x, t.b.x, t.c.x}), std::min({t.a.y, t.b.y, t.c.y}),
          std::min({t.a.z, t.b.z, t.c.z})},
        {std::max({t.a.x, t.b.x, t.c.x}), std::max({t.a.y, t.b.y, t.c.y}),
          std::max({t.a.z, t.b.z, t.c.z})}});
  }
  load_refined_views();double extra = 2 * std::hypot(.0596, .24353) * sin(domain.tilt / 2);
  for(auto & v:views) {
    spaceviews.push_back({v, origin_polygon(v, extra),
        inside_outer_solid({v.cam.x, v.cam.y, (domain.camera_lo + domain.camera_hi) / 2})});
  }
}
#ifndef GLOBAL_3D_CELL_NO_MAIN
int main(int argc, char **argv)
{
  if(argc < 6 || argc > 7) {
    std::cerr << "global_3d SCENE TARGET_CSV OUTDIR PATCH_RADIUS PROFILE [LIMIT]\n";return 2;
  }
  output_directory = argv[3];std::filesystem::create_directories(output_directory);
  domain.patch_radius = std::stod(argv[4]);std::string profile = argv[5];
  if(profile == "wide-lower") {
    domain.camera_lo = .20;domain.camera_hi = .30;domain.tilt = 2 * pi / 180;
    domain.target_lo = 1.05;domain.target_hi = 1.30;
  } else if(profile == "planar-lower" || profile == "planar-upper") {
    domain.camera_lo = .24352999;domain.camera_hi = .24353001;domain.tilt = 0;
    domain.target_lo = profile == "planar-upper" ? 1.30 : 1.05;
    domain.target_hi = profile == "planar-upper" ? 1.55 : 1.30;
  } else {std::cerr << "Unknown declared profile\n";return 2;}
  if(!std::isfinite(domain.patch_radius) || domain.patch_radius < 0 || domain.patch_radius > 1) {
    std::cerr << "Invalid patch radius\n";return 2;
  }
  size_t limit = argc >= 7 ? std::stoul(argv[6]) : 0;auto start = std::chrono::steady_clock::now();
  prepare(argv[1]);std::ifstream in(argv[2]);
  if(!in) {throw std::runtime_error("missing targets");} std::string line;std::getline(in, line);
  std::ofstream out(output_directory + "/results.csv");
  out << "x_m,y_m,visible,waypoint,heading\n" << std::setprecision(17);size_t count = 0, seen = 0;
  while(std::getline(in, line)) {
    std::istringstream s(line);std::string x, y;std::getline(s, x, ',');std::getline(s, y, ',');
    V target{std::stod(x), std::stod(y), 0};int vi = visible3(target, .015);count++;seen += vi >= 0;
    out << target.x << ',' << target.y << ',' << (vi >= 0) << ',' << (vi >=
    0 ? spaceviews[vi].nominal.wi + 1 : 0) << ',' << (vi >=
    0 ? spaceviews[vi].nominal.hi : -1) << '\n';if(count % 500 == 0) {
      std::cerr << "tested=" << count << " certified=" << seen << '\n';
    }
    if(limit && count >= limit) {
      break;
    }
  }
  json j = {{"conditional_only", true}, {"route_stops", sc::warehouse_waypoints().size()},
    {"camera_height_interval_m", {domain.camera_lo, domain.camera_hi}},
    {"residual_tilt_rotation_bound_deg", domain.tilt * 180 / pi},
    {"mount_tilt_xy_uncertainty_m", 2 * std::hypot(.0596, .24353) * sin(domain.tilt / 2)},
    {"target_height_interval_m", {domain.target_lo, domain.target_hi}},
    {"target_extra_xy_radius_m", domain.patch_radius}, {"tested_cells", count},
    {"continuous3d_clear_and_framed", seen}, {"remaining_unproved", count - seen},
    {"actual_domain_verified", false}, {"central_roi_support_verified", false},
    {"recognition_verified", false}, {"full_coverage", false}, {"E7_pass_claimed", false},
    {"wall_seconds",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()}};
  std::ofstream(output_directory + "/summary.json") << j.dump(2) << '\n';
  std::cout << j.dump(2) << '\n';
}

#endif
