// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Synthetic geometry and numerical corroboration, not simulator acceptance.
#define GLOBAL_3D_CELL_NO_MAIN
#include "global-3d-cell-proof.cpp"
void box_obstacle(V center, V size)
{
  fixed_tris.clear();obstacles.clear();Solid s;s.type = "box";s.tf.p = center;s.size = size;
  append_box(s);for(auto & t:fixed_tris) {
    obstacles.push_back({t,
        {std::min({t.a.x, t.b.x, t.c.x}), std::min({t.a.y, t.b.y, t.c.y}),
          std::min({t.a.z, t.b.z, t.c.z})},
        {std::max({t.a.x, t.b.x, t.c.x}), std::max({t.a.y, t.b.y, t.c.y}),
          std::max({t.a.z, t.b.z, t.c.z})}});
  }
}
int main(int argc, char **argv)
{
  if(argc != 4 && argc != 5) {
    return 2;
  }
  domain.patch_radius = argc == 5 ? std::stod(argv[4]) : 0;size_t checks = 0;
  auto need = [&](bool good){
      if(!good) {
        throw std::runtime_error("3d certificate self-test #" + std::to_string(checks + 1));
      }
      checks++;
    };std::vector<V> volume;for(double x:{-.03, .03}) {
    for(double y:{-.03, .03}) {
      for(double z:{.2, .3}) {
        volume.push_back({x, y, z});
      }
    }
  }
  for(double x:{4.985, 5.015}) {
    for(double y:{-.015, .015}) {
      for(double z:{1.05, 1.3}) {
        volume.push_back({x, y, z});
      }
    }
  }
  Body hb = enclosing_hull(volume);for(V p:volume) {
    for(auto & h:hb.planes) {
      need(dot(h.n, p) <= h.d);
    }
  }
  box_obstacle({4.5, 0, .4}, {.4, .5, .8});need(clear_volume(volume));
  box_obstacle({4.5, 0, .6}, {.4, .5, 1.2});need(!clear_volume(volume));
  box_obstacle({.5, 0, .4}, {.4, .5, .8});need(!clear_volume(volume));obstacles.clear();
  Tri tangent{volume[0], volume[1], volume[2]};
  obstacles.push_back({tangent, {-1, -1, -1}, {10, 10, 10}});need(!clear_volume(volume));
  solids.clear();Solid enclosing;enclosing.name = "synthetic_enclosing_box";enclosing.type = "box";
  enclosing.size = {6, 2, 3};enclosing.tf.p = {2.5, 0, .7};solids.push_back(enclosing);
  need(inside_outer_solid({0, 0, .25}));solids.clear();fixed_tris.clear();obstacles.clear();
  prepare(argv[1]);std::ifstream in(argv[2]);std::string l;std::getline(in, l);
  size_t flags = 0, samples = 0;auto rotate_axis = [](V p, V axis, double angle){
      double norm = sqrt(dot(axis, axis));axis = axis * (1 / norm);
      return p * cos(angle) + cross(axis,
      p) * sin(angle) + axis * (dot(axis, p) * (1 - cos(angle)));
    };while(std::getline(in, l) && flags < 40) {
    std::istringstream ss(l);std::string a, b;std::getline(ss, a, ',');std::getline(ss, b, ',');
    V root{std::stod(a), std::stod(b), 0};int vi = -1;
    for(size_t k = 0; k < spaceviews.size(); k++) {
      if(frustum(spaceviews[k].nominal, root, .015)) {
        vi = k;break;
      }
    }
    if(vi < 0) {
      continue;
    }
    flags++;auto & v = spaceviews[vi].nominal;for(int pos = -1; pos < 8; pos++) {
      for(int yi = -1; yi <= 1; yi++) {
        for(int ti = 0; ti < 8; ti++) {
          for(double zcam:{domain.camera_lo, domain.camera_hi}) {
            double yaw = v.yaw + yi * sc::kMaximumHeadingErrorRad;
            V axis{cos(2 * pi * ti / 8), sin(2 * pi * ti / 8), 0};
            V m = rotate_axis({-.0596, 0, .24353}, axis, domain.tilt),
              f = rotate_axis({1, 0, 0}, axis, domain.tilt),
              left = rotate_axis({0, 1, 0}, axis, domain.tilt),
              up = rotate_axis({0, 0, 1}, axis, domain.tilt);auto yawrot = [&](V p){
                return V{p.x * cos(yaw) - p.y * sin(yaw), p.x * sin(yaw) + p.y * cos(yaw), p.z};
              };m = yawrot(m);f = yawrot(f);left = yawrot(left);up = yawrot(up);
            double bx = v.x, by = v.y;if(pos >= 0) {
              bx += v.gate * cos(2 * pi * pos / 8);by += v.gate * sin(2 * pi * pos / 8);
            }
            V cam{bx + m.x, by + m.y, zcam};for(double dx:{-.015, .015}) {
              for(double dy:{-.015, .015}) {
                V targetroot{root.x + dx, root.y + dy, 0};V delta = targetroot - cam;
                double rr = std::hypot(delta.x, delta.y), rd = dot(delta, f);
                if(rr < 2.7 - 1e-9 || rr > 8 + 1e-9 || rd < 2.611 - 1e-9) {
                  throw std::runtime_error("root range/depth sample violates certificate");
                }
                for(int k = 0; k < (domain.patch_radius > 0 ? 8 : 1); k++) {
                  for(double h:{domain.target_lo, domain.target_hi}) {
                    V target{targetroot.x + domain.patch_radius * cos(2 * pi * k / 8),
                      targetroot.y + domain.patch_radius * sin(2 * pi * k / 8), h};
                    V q = target - cam;
                    double depth = dot(q, f), u = 160 - 221.76500408 * dot(q, left) / depth,
                      w = 120 - 221.76500408 * dot(q, up) / depth;
                    if(depth < .3 - 1e-9 || u < 0 - 1e-8 || u > 319 + 1e-8 || w < 0 - 1e-8 ||
                      w > 239 + 1e-8)
                    {
                      throw std::runtime_error("patch frustum sample violates certificate");
                    }
                    samples++;
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  need(flags > 0 && samples > 0);
  json result = {{"geometric_checks", checks}, {"frustum_positive_cases", flags},
    {"sampled_actual_pose_patch_cases", samples}, {"all_checks_pass", true},
    {"not_actual_simulator_evidence", true}};std::filesystem::create_directories(argv[3]);
  std::ofstream(std::string(argv[3]) + "/tests.json") << result.dump(2) << '\n';
  std::cout << result.dump(2) << '\n';
}
