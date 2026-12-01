// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Run from the repository root; all numerical outputs go to OUTPUT_DIRECTORY.
// Compile from the repository root (the command continues on the next line):
// g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include
//     docs/coverage-tools/west_certificate.cpp -o /tmp/west_certificate
// /tmp/west_certificate [MAP.pgm] [OUTPUT_DIRECTORY]
// Defaults: course warehouse.pgm and /tmp/cse180-coverage-proofs.
#include "pocket_proof_common.cpp"  // NOLINT(build/include)

int main(int argc, char ** argv)
{
  namespace proof = coverage_proof;
  try {
    const auto args = proof::arguments(argc, argv);
    Grid grid(args.map);
    // Eight map-only safe-floor counterexamples, not person placements.
    const std::string fixture = "docs/assets/coverage-strong-safe-counterexamples-baseline71.csv";
    const auto targets = proof::read_targets(fixture, 8);
    const proof::View view{{-11.75, -15.5}, 0.0, sc::kPi / 2, 0.25};
    const auto finite = proof::probes(grid, view, targets,
      args.output / "coverage-west-view-probes.csv", false, true);
    const auto dense = proof::probes(grid, view, targets,
      args.output / "coverage-west-view-dense-probes.csv", true, true);
    auto los = proof::los_envelope(grid, view, targets,
      args.output / "coverage-west-view-los.csv");
    los["source"] = "docs/coverage-tools/pocket_proof_common.cpp";
    los["generator"] = "docs/coverage-tools/west_certificate.cpp";
    los["results_artifact"] = "docs/assets/coverage-west-view-bounds.json";
    los["generated_csv_basename"] = "coverage-west-view-los.csv";
    proof::Document bounds = proof::Document::array();
    for (Point target : targets) {bounds.push_back(proof::target_bound(view, target));}
    const auto clearance = proof::clearance_document(grid, view);
    auto finite_doc = proof::probe_document(finite), dense_doc = proof::probe_document(dense);
    finite_doc["csv"] = "docs/assets/coverage-west-view-probes.csv";
    dense_doc["boundary_directions"] = 360;
    dense_doc["heading_samples"] = 41;
    dense_doc["includes_center"] = true;
    dense_doc["generated_csv_basename"] = "coverage-west-view-dense-probes.csv";
    dense_doc["generator"] = "docs/coverage-tools/west_certificate.cpp";
    // The full-route finite audit is a separate generator/artifact. Do not
    // present its finite samples as this view's continuous point certificate.
    const proof::Document route_audit = {
      {"generator", "docs/coverage-tools/fixed-witness-audit.cpp"},
      {"summary_artifact", "docs/assets/coverage-strong-safe-summary.json"},
      {"gap_csv", "docs/assets/coverage-strong-safe-gaps.csv"},
      {"witness_csv", "docs/assets/coverage-strong-safe-witnesses.csv"},
      {"route_source", "search/include/search/coverage_plan.hpp"},
      {"proof_kind", "one fixed waypoint and one intended heading per target, visible at "
        "all 9 own-position probes times 3 own-yaw errors; finite, not continuous"}};
    const proof::Document document = {
      {"kind", "offline_2d_map_point_visibility_bounds"},
      {"viewpoint", {{"x_m", view.p.x}, {"y_m", view.p.y},
          {"first_heading_rad", view.first_heading}, {"intended_heading_rad", view.intended_heading},
          {"position_tolerance_m", view.tolerance},
          {"heading_tolerance_rad", sc::kMaximumHeadingErrorRad}}},
      {"sensor", proof::sensor_document()}, {"map", proof::map_document(args, grid)},
      {"target_fixture", fixture}, {"clearance", clearance}, {"targets", bounds},
      {"finite_validation", finite_doc}, {"dense_validation", dense_doc},
      {"continuous_los_outer_envelope", los}, {"strong_route_validation", route_audit},
      {"proof_notes", proof::proof_notes()},
      {"scope", "The eight west target bounds cover the declared continuous disk/yaw set "
        "in the fixed 2D raster model. The separate whole-route proof is only a finite "
        "target/pose/yaw audit. Neither proves physical execution, full-floor visibility, "
        "localization accuracy, whole-body visibility or recognition."},
      {"reproduction", {
          {"source", "docs/coverage-tools/west_certificate.cpp"},
          {"shared_source", "docs/coverage-tools/pocket_proof_common.cpp"},
          {"compile_command", "g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include "
            "docs/coverage-tools/west_certificate.cpp -o /tmp/west_certificate"},
          {"run_command", "/tmp/west_certificate "
            "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm /tmp/cse180-coverage-proofs"},
          {"output_directory_argument", "argv[2]; default /tmp/cse180-coverage-proofs"},
          {"dense_csv_is_generated_not_committed", true}}}};
    proof::write_json(args.output / "coverage-west-view-bounds.json", document);
    const bool valid = proof::certificate_passes(bounds, clearance, los, finite, dense);
    std::cout << "west finite=" << finite.passed << '/' << finite.total
              << " dense=" << dense.passed << '/' << dense.total
              << " declared_2d_bounds_valid=" << valid << '\n';
    return valid ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
