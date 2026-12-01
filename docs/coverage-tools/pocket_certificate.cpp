// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Run from the repository root; all numerical outputs go to OUTPUT_DIRECTORY.
// Compile from the repository root (the command continues on the next line):
// g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include
//     docs/coverage-tools/pocket_certificate.cpp -o /tmp/pocket_certificate
// /tmp/pocket_certificate [MAP.pgm] [OUTPUT_DIRECTORY]
// Defaults: course warehouse.pgm and /tmp/cse180-coverage-proofs.
#include "pocket_proof_common.cpp"  // NOLINT(build/include)

int main(int argc, char ** argv)
{
  namespace proof = coverage_proof;
  try {
    const auto args = proof::arguments(argc, argv);
    Grid grid(args.map);
    // Fixed-map floor sample centers from a historical coverage residual audit;
    // these are not person positions or detector-validation placements.
    const std::string fixture =
      "docs/assets/coverage-body-clearance-audit-baseline77-min3_2.csv";
    const auto targets = proof::read_targets(fixture, 4);
    const proof::View view{{-9.121, 19.739}, 3 * sc::kPi / 16, 3 * sc::kPi / 16, 0.03};
    const auto finite = proof::probes(grid, view, targets,
      args.output / "coverage-near-pocket-probes.csv", false);
    const auto dense = proof::probes(grid, view, targets,
      args.output / "coverage-near-pocket-dense-probes.csv", true);
    auto los = proof::los_envelope(grid, view, targets,
      args.output / "coverage-near-pocket-los.csv");
    los["source"] = "docs/coverage-tools/pocket_proof_common.cpp";
    los["generator"] = "docs/coverage-tools/pocket_certificate.cpp";
    los["results_artifact"] = "docs/assets/coverage-near-pocket-bounds.json";
    los["generated_csv_basename"] = "coverage-near-pocket-los.csv";
    proof::Document bounds = proof::Document::array();
    for (Point target : targets) {bounds.push_back(proof::target_bound(view, target));}
    auto clearance = proof::clearance_document(grid, view);
    clearance["minimum_recomputed_local_conservative_estimator_in_dense_probes_m"] =
      dense.min_conservative_estimator;
    auto finite_doc = proof::probe_document(finite), dense_doc = proof::probe_document(dense);
    finite_doc["csv"] = "docs/assets/coverage-near-pocket-probes.csv";
    dense_doc["boundary_directions"] = 360;
    dense_doc["heading_samples"] = 41;
    dense_doc["includes_center"] = true;
    dense_doc["generator"] = "docs/coverage-tools/pocket_certificate.cpp";
    dense_doc["generated_csv_basename"] = "coverage-near-pocket-dense-probes.csv";
    dense_doc["finite_108_csv"] = "docs/assets/coverage-near-pocket-probes.csv";

    // Retain the explicitly requested unsuccessful .05 m alternatives. They
    // are negative geometry checks, never credited production viewpoints.
    std::ofstream alternatives(args.output / "coverage-near-pocket-alternatives.csv");
    if (!alternatives) {throw std::runtime_error("cannot write alternatives CSV");}
    alternatives << "x_m,y_m,xy_gate_m,passed,total,min_sampled_camera_range_m,"
      "min_sampled_optical_depth_m,min_sampled_exact_base_clearance_m\n"
                 << std::setprecision(17);
    proof::Document negative_cases = proof::Document::array();
    for (double x : {-9.100, -9.095}) {
      const proof::View alternative{{x, 19.745}, view.first_heading, view.intended_heading, 0.05};
      const auto result = proof::probes(grid, alternative, targets, {}, false);
      alternatives << x << ",19.745,0.05," << result.passed << ',' << result.total << ','
                   << result.min_range << ',' << result.min_optical << ','
                   << result.min_exact_clearance << '\n';
      auto row = proof::probe_document(result);
      row["x_m"] = x; row["y_m"] = 19.745; row["position_tolerance_m"] = 0.05;
      negative_cases.push_back(row);
    }
    const proof::Document document = {
      {"kind", "offline_2d_map_point_visibility_bounds"},
      {"viewpoint", {{"x_m", view.p.x}, {"y_m", view.p.y},
          {"first_heading_rad", view.first_heading}, {"intended_heading_rad", view.intended_heading},
          {"position_tolerance_m", view.tolerance},
          {"heading_tolerance_rad", sc::kMaximumHeadingErrorRad}}},
      {"sensor", proof::sensor_document()}, {"map", proof::map_document(args, grid)},
      {"target_fixture", fixture}, {"clearance", clearance}, {"targets", bounds},
      {"finite_validation", finite_doc}, {"dense_validation", dense_doc},
      {"negative_alternatives", negative_cases}, {"continuous_los_outer_envelope", los},
      {"proof_notes", proof::proof_notes()},
      {"reproduction", {
          {"source", "docs/coverage-tools/pocket_certificate.cpp"},
          {"shared_source", "docs/coverage-tools/pocket_proof_common.cpp"},
          {"compile_command", "g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include "
            "docs/coverage-tools/pocket_certificate.cpp -o /tmp/pocket_certificate"},
          {"run_command", "/tmp/pocket_certificate "
            "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm /tmp/cse180-coverage-proofs"},
          {"output_directory_argument", "argv[2]; default /tmp/cse180-coverage-proofs"},
          {"dense_csv_is_generated_not_committed", true}}}};
    proof::write_json(args.output / "coverage-near-pocket-bounds.json", document);
    const bool valid = proof::certificate_passes(bounds, clearance, los, finite, dense);
    std::cout << "pocket finite=" << finite.passed << '/' << finite.total
              << " dense=" << dense.passed << '/' << dense.total
              << " declared_2d_bounds_valid=" << valid << '\n';
    return valid ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
