// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent source-body validation, never a production navigation input.
#include "../coverage-boundary-tools/geometry.hpp"
#include <limits>
constexpr double pi = 3.14159265358979323846;
struct Plane{V n;double d;};
struct Body{std::string name;std::vector<V> vertices;std::vector<Plane> planes;double r = 0;};
std::vector<Tri> fixed_tris;
void plane(Body & b, V a, V c, V d)
{
  V n = cross(c - a, d - a);
  double norm = std::sqrt(dot(n, n));
  if (!std::isfinite(norm) || norm < 1e-12) {throw std::runtime_error("degenerate body face");}
  n = n * (1 / norm);
  V centroid{0, 0, 0};
  for(auto v:b.vertices) {
    centroid = centroid + v;
  }
  centroid = centroid * (1.0 / b.vertices.size());
  double k = dot(n, a);
  if(dot(n, centroid) > k) {
    n = n * (-1);
    k = -k;
  }
  for(auto v:b.vertices) {
    if(dot(n, v) > k + 1e-6) {
      throw std::runtime_error("body not convex");
    }
  }
  b.planes.push_back({n, k});
}
Body male(const char *path)
{
  Body b;
  b.name = "male_source_collision";
  std::ifstream f(path);
  std::string line;
  std::vector<std::vector<int>> faces;
  while(std::getline(f, line)) {
    std::istringstream s(line);
    std::string kind;
    s >> kind;
    if(kind == "v") {
      V p;
      s >> p.x >> p.y >> p.z;
      if (!s || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        throw std::runtime_error("invalid OBJ vertex");
      }
      b.vertices.push_back(p);
    }
    if(kind == "f") {
      std::vector<int> a;
      std::string t;
      while(s >> t) {
        a.push_back(std::stoi(t) - 1);
      }
      faces.push_back(a);
    }
  }
  if(b.vertices.size() != 8 || faces.size() != 6) {
    throw std::runtime_error("unexpected model OBJ topology");
  }
  std::map<std::pair<int, int>, int> edges;
  for(auto a:faces) {
    if (a.size() != 4) {throw std::runtime_error("expected closed quad collision prism");}
    for (int index : a) {
      if (index < 0 || index >= static_cast<int>(b.vertices.size())) {
        throw std::runtime_error("OBJ face index outside vertex array");
      }
    }
    for (size_t i = 0; i < a.size(); ++i) {
      auto edge = std::minmax(a[i], a[(i + 1) % a.size()]);
      ++edges[edge];
    }
    plane(b, b.vertices[a[0]], b.vertices[a[1]], b.vertices[a[2]]);
  }
  for (const auto & edge : edges) {
    if (edge.second != 2) {throw std::runtime_error("collision prism is not closed");}
  }
  for(auto v:b.vertices) {
    b.r = std::max(b.r, std::hypot(v.x, v.y));
  }
  return b;
}
Body box(const json & entry)
{
  Body b;
  b.name = entry.at("name");
  T transform;
  for(const auto & p:entry.at("poses")) {
    transform = transform * pose(p);
  }
  const auto size = entry.at("size");
  if (size.size() != 3) {throw std::runtime_error("box needs three dimensions");}
  for (const auto & value : size) {
    if (!std::isfinite(value.get<double>()) || value.get<double>() <= 0) {
      throw std::runtime_error("invalid box size");
    }
  }
  for(int i = 0; i < 8; i++) {
    b.vertices.push_back(transform.f({(i & 1 ? 1 : -1) * size.at(0).get<double>() / 2,
        (i & 2 ? 1 : -1) * size.at(1).get<double>() / 2,
        (i & 4 ? 1 : -1) * size.at(2).get<double>() / 2}));
  }
  int fs[6][3] = {{0, 1, 3}, {4, 6, 7}, {0, 4, 5}, {2, 3, 7}, {0, 2, 6}, {1, 5, 7}};
  for(auto & f:fs) {
    plane(b, b.vertices[f[0]], b.vertices[f[1]], b.vertices[f[2]]);
  }
  for(auto v:b.vertices) {
    b.r = std::max(b.r, std::hypot(v.x, v.y));
  }
  return b;
}
void append_box(const Solid & s)
{
  int face[12][3] = {{0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5}, {0, 4, 5}, {0, 5, 1}, {2, 3, 7},
    {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3}};
  std::array<V, 8> vs;
  for(int i = 0; i < 8;
    i++)
  {
    vs[i] = s.tf.f({(i & 1 ? 1 : -1) * s.size.x / 2, (i & 2 ? 1 : -1) * s.size.y / 2,
          (i & 4 ? 1 : -1) * s.size.z / 2});
  }
  for(auto & f:face) {
    fixed_tris.push_back({vs[f[0]], vs[f[1]], vs[f[2]]});
  }
}
void append_cylinder(const Solid & s)
{
  constexpr int N = 144;
  for(int i = 0; i < N; i++) {
    double a = 2 * pi * i / N, b = 2 * pi * (i + 1) / N;
    V p = s.tf.f({s.radius * std::cos(a), s.radius * std::sin(a), -s.length / 2}),
      q = s.tf.f({s.radius * std::cos(b), s.radius * std::sin(b), -s.length / 2}),
      r = s.tf.f({s.radius * std::cos(a), s.radius * std::sin(a), s.length / 2}),
      t = s.tf.f({s.radius * std::cos(b), s.radius * std::sin(b), s.length / 2}),
      lo = s.tf.f({0, 0, -s.length / 2}), hi = s.tf.f({0, 0, s.length / 2});
    fixed_tris.push_back({p, q, r});
    fixed_tris.push_back({q, t, r});
    fixed_tris.push_back({lo, q, p});
    fixed_tris.push_back({hi, r, t});
  }
}
std::vector<V> clipplane(const std::vector<V> & poly, const Plane & p, double margin)
{
  std::vector<V> out;
  if(poly.empty()) {
    return out;
  }
  V a = poly.back();
  double da = dot(p.n, a) - p.d + margin;
  for(V b:poly) {
    double db = dot(p.n, b) - p.d + margin;
    bool ai = da <= 0, bi = db <= 0;
    if(ai != bi) {
      double t = da / (da - db);
      out.push_back(a + (b - a) * t);
    }
    if(bi) {
      out.push_back(b);
    }
    a = b;
    da = db;
  }
  return out;
}
bool triangle_witness(Tri t, const Body & body, V root, double yaw, double margin)
{
  double c = std::cos(yaw), s = std::sin(yaw);
  std::vector<V> poly;
  for(V v:{t.a, t.b, t.c}) {
    v = v - root;
    poly.push_back({c *v.x + s * v.y, -s * v.x + c * v.y, v.z});
  }
  for(auto & p:body.planes) {
    poly = clipplane(poly, p, margin);
    if(poly.empty()) {
      return false;
    }
  }
  return true;
}
std::vector<Body> source_bodies(const json & fixture)
{
  std::vector<Body> bodies;
  for(const auto & entry:fixture.at("bodies")) {
    const std::string name = entry.at("name");
    if (name.empty() ||
      name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_") !=
      std::string::npos) {throw std::runtime_error("invalid source body name");}
    for (const auto & values : entry.at("poses")) {
      if (values.size() != 6) {throw std::runtime_error("body pose needs six values");}
      for (const auto & v : values) {
        if (!std::isfinite(v.get<double>())) {
          throw std::runtime_error("nonfinite body pose");
        }
      }
      if (entry.at("type") == "mesh") {
        for (const auto & v : values) {
          if (v.get<double>() != 0) {
            throw std::runtime_error("unexpected mesh source pose");
          }
        }
      }
    }
    if(entry.at("type") == "box") {
      bodies.push_back(box(entry));
    } else if (entry.at("type") == "mesh") {
      Body b = male(entry.at("path").get<std::string>().c_str());
      b.name = entry.at("name");
      T transform;
      for(const auto & p:entry.at("poses")) {
        transform = transform * pose(p);
      }
      const auto scale = entry.at("scale");
      if(transform.p.x != 0 || transform.p.y != 0 || transform.p.z != 0 || scale != json::array({1,
          1, 1}))
      {
        throw std::runtime_error("mesh fixture requires actual unscaled origin-aligned source");
      }
      bodies.push_back(b);
    } else {
      throw std::runtime_error("unsupported source body geometry");
    }
  }
  if (bodies.empty()) {throw std::runtime_error("no source bodies");}
  return bodies;
}
int run(int argc, char **argv)
{
  if(argc != 5 && argc != 6) {
    std::cerr << "body_occupancy SCENE.json BODIES.json GAPS.csv OUTDIR [CELL_RADIUS_M]\n";
    return 2;
  }
  const double cell_radius = argc == 6 ? std::stod(argv[5]) : 0.0;
  if (!std::isfinite(cell_radius) || cell_radius < 0 || cell_radius > 0.1) {
    throw std::runtime_error("invalid cell-position radius");
  }
  output_directory = argv[4];
  std::filesystem::create_directories(output_directory);
  load_geometry(argv[1]);
  fixed_tris = tris;
  for(auto & s:solids) {
    if(s.type == "box") {
      append_box(s);
    } else {
      append_cylinder(s);
    }
  }
  std::ifstream fixture_file(argv[2]);
  json fixture;
  fixture_file >> fixture;
  std::vector<Body> bodies = source_bodies(fixture);
  if(bodies.empty()) {throw std::runtime_error("no source bodies");} for(auto & body:bodies) {
    V origin{0, 0, 0};
    Tri inner{{-.01, -.01, .8}, {.01, -.01, .8}, {0, .01, .8}},
    outer{{10, 0, 0}, {10, 1, 0}, {10, 0, 1}}, floor{{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}};
    if(!triangle_witness(inner, body, origin, 0, .001) || triangle_witness(outer, body, origin, 0,
      0) || triangle_witness(floor, body, origin, 0, .001))
    {
      throw std::runtime_error("body clipping selfcheck");
    }
  }
  std::ifstream in(argv[3]);
  std::string l;
  std::getline(in, l);
  std::vector<V> roots;
  std::vector<bool> internal;
  while(std::getline(in, l)) {
    std::istringstream ss(l);
    std::string a, b, c;
    std::getline(ss, a, ',');
    std::getline(ss, b, ',');
    std::getline(ss, c, ',');
    roots.push_back({std::stod(a), std::stod(b), 0});
    if (!std::isfinite(roots.back().x) || !std::isfinite(roots.back().y)) {
      throw std::runtime_error("nonfinite target center");
    }
    internal.push_back(roots.back().x >= -15 && roots.back().x <= 15 && roots.back().y >= -25 &&
      roots.back().y <= 25);
  }
  json summary = {{"scope",
    "Independent validation body occupancy, no production or live simulator inputs"},
    {"body_fixture", fixture}, {"yaw_spacing_degrees", 1}, {"input_targets", roots.size()},
    {"cell_position_radius_m", cell_radius},
    {"fixed_triangles_including_inner_cylinder_144gons", fixed_tris.size()},
    {"source_body_z_placement_m", 0}, {"results", json::array()}};
  for(auto & body:bodies) {
    // A fixed collision point remains inside the body over the whole yaw
    // interval and root-translation disk, by the triangle inequality.
    double margin = body.r * pi / 360 + cell_radius + 1e-7;
    int excluded = 0, excluded_internal = 0;
    std::ofstream out(output_directory + "/" + body.name + ".csv"),
    angles(output_directory + "/" + body.name + "-unexcluded-yaws.csv");
    out
                                                                                                                                                                                                                                                                                                                                                                            <<
      "x_m,y_m,internal,all_yaws_proven_collision,certified_yaw_intervals,total_intervals,zero_margin_surface_intersections,first_unexcluded_yaw_degrees\n"
                                                                                                                                                                                                                                                                                                                                                                            <<
      std::setprecision(17);
    angles << "x_m,y_m,internal,yaw_degrees,zero_margin_surface_intersection\n" <<
      std::setprecision(17);
    for(size_t ri = 0; ri < roots.size(); ri++) {
      V root = roots[ri];
      std::vector<Tri> near;
      for(auto & t:fixed_tris) {
        double loX = std::min({t.a.x, t.b.x, t.c.x}), hiX = std::max({t.a.x, t.b.x, t.c.x}),
          loY = std::min({t.a.y, t.b.y, t.c.y}), hiY = std::max({t.a.y, t.b.y, t.c.y}),
          loZ = std::min({t.a.z, t.b.z, t.c.z}), hiZ = std::max({t.a.z, t.b.z, t.c.z});
        if(hiX < root.x - body.r || loX > root.x + body.r || hiY < root.y - body.r ||
          loY > root.y + body.r || loZ > 1.786 || hiZ < 0)
        {
          continue;
        }
        near.push_back(t);
      }
      bool invariant_origin = false;
      int disagreements = 0;
      for(double height:{.02, .05, .1, .3, .5, .8, 1., 1.5, 1.7}) {
        V q{0, 0, height};
        bool interior = true;
        for(auto & plane:body.planes) {
          // An axis point is invariant under yaw, but still needs translation
          // clearance inside the body to certify every root within a cell.
          interior = interior && dot(plane.n, q) < plane.d - cell_radius - 1e-6;
        }
        if(interior && !contains({root.x, root.y, height}, disagreements).empty()) {
          invariant_origin = true;
        }
      }
      if(disagreements) {
        throw std::runtime_error("origin membership rays disagree");
      }
      int certified = 0, zero = 0, first = -1;
      for(int deg = 0; deg < 360; deg++) {
        double yaw = deg * pi / 180;
        bool strict = invariant_origin, contact = invariant_origin;
        for(auto & t:near) {
          if(strict) {
            break;
          }
          if(triangle_witness(t, body, root, yaw, margin)) {
            strict = true;
            contact = true;
            break;
          }
          if(!contact) {
            contact = triangle_witness(t, body, root, yaw, 0);
          }
        }
        certified += strict;
        zero += contact;
        if(!strict) {
          if(first < 0) {
            first = deg;
          }
          angles << root.x << ',' << root.y << ',' << internal[ri] << ',' << deg << ',' <<
            contact << '\n';
        }
      }
      bool all = certified == 360;
      excluded += all;
      excluded_internal += all && internal[ri];
      out << root.x << ',' << root.y << ',' << internal[ri] << ',' << all << ',' << certified <<
        ",360," << zero << ',' << first << '\n';
    }
    summary["results"].push_back({{"body", body.name}, {"vertices", body.vertices.size()},
        {"planes", body.planes.size()}, {"maximum_xy_radius_m", body.r},
        {"required_interior_margin_m", margin}, {"all_yaw_collision_proven", excluded},
        {"all_yaw_collision_proven_internal", excluded_internal},
        {"not_excluded_targets", roots.size() - excluded}});
  }
  summary["limitations"] = {"Only source collision bodies atz0; no universal human exclusion",
    "Zero cell radius tests point centers; positive radius bounds every declared root translation in a disk",
    "A clipped fixed surface inside an eroded body proves positive collision for its complete +/-0.5deg yaw interval by XY radius bound",
    "Nonexcluded orientations are not free-placement proof: analytic-cylinder outer approximation and full exact intersection would need additional checks",
    "Source collision mesh differs from visual silhouettes; no recognition or actual source camera data"};
  std::ofstream(output_directory + "/summary.json") << summary.dump(2) << '\n';
  std::cout << summary.dump(2) << '\n';
  return 0;
}

int self_test()
{
  int checks = 0;
  const auto require = [&checks](bool good) {
      if (!good) {throw std::runtime_error("body geometry self-test failed");}
      ++checks;
    };
  const auto rejects = [&require](auto action) {
      try {
        action();
      } catch (const std::exception &) {
        require(true);
        return;
      }
      require(false);
    };
  json entry = {{"name", "synthetic"}, {"type", "box"}, {"size", {2, 2, 2}},
    {"poses", {{0, 0, 1, 0, 0, 0}}}};
  const Body body = box(entry);
  require(body.vertices.size() == 8 && body.planes.size() == 6);
  const V root{0, 0, 0};
  const Tri inner{{-.1, -.1, 1}, {.1, -.1, 1}, {0, .1, 1}};
  require(triangle_witness(inner, body, root, 0, .01));
  require(!triangle_witness({{10, 0, 0}, {10, 1, 0}, {10, 0, 1}}, body, root, 0, 0));
  // All three vertices lie outside the body; the triangle interior crosses it.
  require(triangle_witness({{-2, 0, 1}, {2, 0, 1}, {0, 2, 1}}, body, root, 0, .01));
  const Tri floor{{-.1, -.1, 0}, {.1, -.1, 0}, {0, .1, 0}};
  require(triangle_witness(floor, body, root, 0, 0));
  require(!triangle_witness(floor, body, root, 0, .01));
  // A center-only collision certificate must not become a whole-cell proof.
  const Tri edge{{.99, -.01, .99}, {.99, .01, .99}, {.99, 0, 1.01}};
  require(triangle_witness(edge, body, root, 0, .005));
  require(!triangle_witness(edge, body, root, 0, .03));
  json narrow = entry;
  narrow["size"] = {.8, .4, 2};
  const Body rotated = box(narrow);
  require(triangle_witness({{2, 3.34, 1}, {2.01, 3.34, 1}, {2, 3.36, 1}},
      rotated, {2, 3, 0}, pi / 2, .01));
  require(!triangle_witness({{2, 3.34, 1}, {2.01, 3.34, 1}, {2, 3.36, 1}},
      rotated, {2, 3, 0}, 0, .01));
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    json invalid = entry;
    invalid["size"][0] = bad;
    rejects([&]() {box(invalid);});
  }
  rejects([&]() {Body invalid; plane(invalid, root, root, root);});
  rejects([&]() {source_bodies({{"bodies", json::array()}});});
  json bad_name = entry;
  bad_name["name"] = "../escape";
  rejects([&]() {source_bodies({{"bodies", {bad_name}}});});
  json bad_pose = entry;
  bad_pose["poses"] = {{0, 0}};
  rejects([&]() {source_bodies({{"bodies", {bad_pose}}});});
  std::cout << json({{"self_test_passed", true}, {"checks", checks}}).dump() << '\n';
  return 0;
}

int main(int argc, char ** argv)
{
  try {
    if (argc == 2 && std::string(argv[1]) == "--self-test") {return self_test();}
    return run(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
