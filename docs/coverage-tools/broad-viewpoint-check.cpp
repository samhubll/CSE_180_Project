// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Validation geometry only. Body pose is supplied by validation, never production.
#define GLOBAL_3D_CELL_NO_MAIN
#include "global-3d-cell-proof.cpp"

int main(int argc, char ** argv)
{
  if (argc != 7 && argc != 8) {
    std::cerr << "broad_viewpoint SCENE.json VISUAL.obj OUTDIR BODY_ROOT_X BODY_ROOT_Y BODY_YAW [WAYPOINT]\n";
    return 2;
  }
  try {
    const V root{std::stod(argv[4]), std::stod(argv[5]), 0};
    const double body_yaw = std::stod(argv[6]);
    if (!std::isfinite(root.x) || !std::isfinite(root.y) || !std::isfinite(body_yaw)) {
      throw std::runtime_error("Nonfinite validation pose");
    }
    output_directory = argv[3];
    std::filesystem::create_directories(output_directory);
    domain.camera_lo = .20; domain.camera_hi = .30; domain.tilt = 2 * pi / 180;
    domain.patch_radius = .46;
    prepare(argv[1]);
    std::ifstream visual(argv[2]);
    if (!visual) {throw std::runtime_error("Missing visual OBJ");}
    std::vector<V> target_xy;
    std::string line;
    double maximum_visual_radius = 0;
    std::size_t source_vertices = 0;
    while (std::getline(visual, line)) {
      if (line.rfind("v ", 0) != 0) {continue;}
      std::istringstream row(line.substr(2)); V p;
      if (!(row >> p.x >> p.y >> p.z) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
        !std::isfinite(p.z)) {throw std::runtime_error("Invalid visual vertex");}
      ++source_vertices;
      maximum_visual_radius = std::max(maximum_visual_radius, std::hypot(p.x, p.y));
      target_xy.push_back({p.x * cos(body_yaw) - p.y * sin(body_yaw),
          p.x * sin(body_yaw) + p.y * cos(body_yaw), 0});
    }
    if (target_xy.size() < 3 || maximum_visual_radius > domain.patch_radius) {
      throw std::runtime_error("Declared visual framing cylinder does not enclose input");
    }
    target_xy = hull(target_xy);
    const std::size_t waypoint_number = argc == 8 ? std::stoul(argv[7]) : 4;
    if (waypoint_number == 0 || waypoint_number > sc::warehouse_waypoints().size()) {
      throw std::runtime_error("Missing requested validation stop");
    }
    const auto waypoint = sc::warehouse_waypoints()[waypoint_number - 1];
    View view;
    view.x = waypoint.x; view.y = waypoint.y; view.yaw = waypoint.yaw;
    view.gate = waypoint.position_tolerance_m;
    view.cam = {view.x - .0596 * cos(view.yaw), view.y - .0596 * sin(view.yaw), 0};
    json records = json::array();
    for (const auto & heights : std::vector<std::pair<double, double>>{{.40, 1.30}, {.02, 1.75}}) {
      domain.target_lo = heights.first; domain.target_hi = heights.second;
      for (double gate : {waypoint.position_tolerance_m, .50}) {
        view.gate = gate;
        for (double half : {0., .015}) {
          std::vector<V> points;
          const double extra = 2 * std::hypot(.0596, .24353) * sin(domain.tilt / 2);
          for (V camera : origin_polygon(view, extra)) {
            for (double z : {domain.camera_lo, domain.camera_hi}) {
              camera.z = z; points.push_back(camera);
            }
          }
          for (V target : target_xy) {
            for (double dx : {-half, half}) {
              for (double dy : {-half, half}) {
                for (double z : {domain.target_lo, domain.target_hi}) {
                  points.push_back({root.x + target.x + dx, root.y + target.y + dy, z});
                }
              }
            }
          }
          const bool outside = !inside_outer_solid({view.cam.x, view.cam.y,
                (domain.camera_lo + domain.camera_hi) / 2});
          records.push_back({{"height_band_m", {heights.first, heights.second}},
              {"source_xy_disk_m", gate}, {"target_root_square_half_m", half},
              {"continuous_calibrated_framing", frustum(view, root, half)},
              {"continuous_fixed_collision_los", outside && clear_volume(points)}});
        }
      }
    }
    const json result = {{"scope",
      "Declared source-body geometry validation at the current broad stop"},
      {"route_stops", sc::warehouse_waypoints().size()}, {"waypoint", waypoint_number},
      {"base_xy_yaw", {view.x, view.y, view.yaw}},
      {"production_xy_gate_m", waypoint.position_tolerance_m},
      {"validation_body_root_xyz", {root.x, root.y, root.z}}, {"validation_body_yaw_rad", body_yaw},
      {"source_visual_vertices", source_vertices},
      {"maximum_visual_xy_radius_m", maximum_visual_radius},
      {"camera_height_interval_m", {domain.camera_lo, domain.camera_hi}},
      {"residual_rotation_bound_deg", 2}, {"source_heading_bound_deg", 10},
      {"records", records}, {"actual_detector_roi_verified", false},
      {"valid_roi_depth_support_verified", false}, {"recognition_verified", false},
      {"all_body_orientations_verified", false}, {"E7_pass_claimed", false},
      {"full_coverage", false}};
    std::ofstream out(output_directory + "/summary.json"); out << result.dump(2) << '\n';
    if (!out) {throw std::runtime_error("Cannot write validation result");}
    std::cout << result.dump(2) << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "broad_viewpoint: " << error.what() << '\n'; return 2;
  }
}
