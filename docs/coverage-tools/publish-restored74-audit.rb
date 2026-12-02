#!/usr/bin/env ruby
# Publish actual offline restored74 checks; no runtime/coverage acceptance inferred.
require 'json'
require 'csv'
require 'set'
require 'digest'
require 'fileutils'
abort 'publish-restored74-audit.rb RUNROOT OLD_GLOBAL_RUN SUBSET_RUN BODY_VIEW_RUN SCENE.json' unless ARGV.size == 5
run, old_global, subset_run, body_view, scene = ARGV
read = ->(path) { JSON.parse(File.read(path)) }
sha = ->(path) { Digest::SHA256.file(path).hexdigest }
key = ->(r) { [Float(r[0]).round(8), Float(r[1]).round(8)] }
header = 'search/include/search/coverage_plan.hpp'
old_header = 'docs/coverage-tools/baseline73-broad/search/coverage_plan.hpp'
map = '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
sources = [header, 'search/test/coverage_map.cpp', 'search/test/test_coverage_plan.cpp',
           'docs/coverage-tools/fixed-witness-audit.cpp', 'docs/coverage-tools/pose-counterexamples.cpp',
           'docs/coverage-tools/global-floor-audit.cpp', 'docs/coverage-tools/joint-cell-proof.cpp',
           'docs/coverage-tools/body-occupancy.cpp', 'docs/coverage-tools/compare-continuous-fans.rb',
           'docs/coverage-tools/global-3d-cell-proof.cpp', 'docs/coverage-tools/global-cell-envelope.hpp',
           'docs/coverage-boundary-tools/geometry.hpp',
           'docs/coverage-tools/route-details.cpp', 'docs/coverage-tools/broad-viewpoint-check.cpp',
           'docs/coverage-tools/publish-restored74-audit.rb']
source_hashes = sources.to_h { |path| [path, sha.call(path)] }
fixed_line = File.readlines(File.join(run, 'strong.log')).last
fixed = fixed_line.scan(/(\w+)=([\d.]+)/).to_h
raise 'Missing fixed-witness result' unless fixed.fetch('sampled_safe').to_i > 0
%w[gaps witnesses].each do |kind|
  FileUtils.cp(File.join(run, "strong-#{kind}.csv"), "docs/assets/coverage-strong-safe-#{kind}.csv")
end
strong = read.call('docs/assets/coverage-strong-safe-summary-baseline73-broad.json')
strong['coverage_input_sha256'] = source_hashes
strong['sampled_safe_targets'] = fixed.fetch('sampled_safe').to_i
strong['witnessed_targets'] = fixed.fetch('witnessed').to_i
strong['remaining_targets'] = fixed.fetch('remaining').to_i
strong['sampled_gap_area_m2'] = strong['remaining_targets'] * 0.0225
File.write('docs/assets/coverage-strong-safe-summary.json', JSON.pretty_generate(strong) + "\n")
old_rows = CSV.read(File.join(old_global, 'unproved.csv'), headers: true)
new_rows = CSV.read(File.join(run, 'global-run/unproved.csv'), headers: true)
old_set = old_rows.map { |r| key.call(r) }.to_set
new_set = new_rows.map { |r| key.call(r) }.to_set
lost, gained = new_set - old_set, old_set - new_set
if lost.empty?
  CSV.open('docs/assets/coverage-continuous2d-certificate-losses.csv','w') { |csv| csv << %w[x_m y_m exact_map_clearance_m prism_entire_cell_all_yaw_collision_proven box_entire_cell_all_yaw_collision_proven] }
else
  FileUtils.cp(File.join(run, 'continuous-loss-details.csv'), 'docs/assets/coverage-continuous2d-certificate-losses.csv')
end
CSV.open('docs/assets/coverage-continuous2d-certificate-gains.csv', 'w') do |csv|
  csv << %w[x_m y_m]
  gained.sort.each { |point| csv << point }
end
loss_bodies = lost.empty? ? { 'results' => [] } : read.call(File.join(run, 'loss-body/summary.json'))
current_global = {
  scope: 'All-known-free whole-cell continuous 2D fixed-collision comparison; not body framing or recognition',
  current_header_sha256: sha.call(header), baseline_header_sha256: sha.call(old_header),
  baseline_header_fixture: old_header,
  historical_full_record: 'docs/data/coverage-global-audit-broad73.json',
  historical_full_record_sha256: sha.call('docs/data/coverage-global-audit-broad73.json'),
  current: read.call(File.join(run, 'global-run/summary.json')),
  baseline_same_method: read.call(File.join(old_global, 'summary.json')),
  continuous_certificates_lost: lost.size, continuous_certificates_gained: gained.size,
  lost_cell_square_area_m2: lost.size * 0.0009,
  gain_cell_square_area_m2: gained.size * 0.0009,
  lost_cell_x_bounds_m: lost.map(&:first).minmax, lost_cell_y_bounds_m: lost.map(&:last).minmax,
  loss_body_wholecell_classification: loss_bodies.fetch('results'),
  loss_body_self_tests: lost.empty? ? { not_run_no_new_loss_cells: true } : read.call(File.join(run, 'body-tests.json')),
  loss_body_scope: 'Two source collision bodies only; nonexcluded is not free placement proof; no original floor removed',
  raw_current_unproved_csv: { path: File.join(run, 'global-run/unproved.csv'), sha256: sha.call(File.join(run, 'global-run/unproved.csv')) },
  raw_baseline_unproved_csv: { path: File.join(old_global, 'unproved.csv'), sha256: sha.call(File.join(old_global, 'unproved.csv')) },
  source_sha256: source_hashes, map_sha256: sha.call(map),
  fixed_scene_sha256: sha.call(scene),
  fixed_collision_mesh_sha256: read.call(scene).flat_map { |entry| entry.fetch('collisions') }
    .filter_map { |collision| collision['path'] }.uniq.to_h { |path| [path, sha.call(path)] },
  current_global_3d_recomputed: false, central_roi_depth_verified: false,
  recognition_verified: false, E7_pass_claimed: false, full_coverage: false
}
File.write('docs/data/coverage-global-audit-restored74.json', JSON.pretty_generate(current_global) + "\n")
subset = read.call(File.join(subset_run, 'summary.json'))
subset['current_header_sha256'] = sha.call(header)
subset['input_classification_scope'] = 'Regression of the same original tight73 3509-miss source-body subset under74 stops; not all current floor'
subset['input_classification_sha256'] = sha.call('docs/assets/coverage-body-cell-classification.csv')
File.write('docs/data/coverage-restored74-subset-joint.json', JSON.pretty_generate(subset) + "\n")
view = read.call(File.join(body_view, 'summary.json'))
view['coverage_header_sha256'] = sha.call(header)
view['validation_pose_source'] = 'Geometry-derived diagnostic root/orientation supplied to offline checker; no spawned pose or production input claimed'
view['fixed_scene_sha256'] = sha.call(scene)
view['source_visual_sha256'] = sha.call('/root/.gz/fuel/fuel.gazebosim.org/openrobotics/models/malevisitoronphone/2/meshes/MaleVisitorStatic.obj')
view['source_sha256'] = { 'docs/coverage-tools/broad-viewpoint-check.cpp' => sha.call('docs/coverage-tools/broad-viewpoint-check.cpp') }
File.write('docs/data/geometry-restored74-view-validation.json', JSON.pretty_generate(view) + "\n")
common = File.readlines(File.join(run, 'common.log')).filter_map do |line|
  match = line.match(/scenario=(\d+).*missed=(\d+)/)
  { scenario: match[1].to_i, missed_safe_targets: match[2].to_i } if match
end
raise 'Expected all 27 common probes' unless common.size == 27
sensitivity = CSV.read('docs/assets/coverage-pose-sensitivity.csv', headers: true)
tests = read.call(File.join(run, 'coverage-tests.json'))
raise 'C++ coverage tests failed' unless tests.fetch('failures') == 0
record = {
  kind: 'offline_restored74_reproduction', runtime_source_identity: nil,
  coverage_input_sha256: source_hashes, map_sha256: sha.call(map),
  source_identity_scope: 'Component hashes only; no workspace build or live mission validated by this offline unit',
  nominal: read.call('docs/assets/coverage-metrics.json'),
  strong_fixed27: strong, common27: common,
  sensitivity27: { samples: sensitivity.size,
    all_known_free_visible_bounds: sensitivity.map { |r| r.fetch('visible_all_free').to_i }.minmax,
    safe_visible_bounds: sensitivity.map { |r| r.fetch('visible_reachable_safe').to_i }.minmax,
    maximum_poses_below_planning_clearance: sensitivity.map { |r| r.fetch('poses_below_planning_clearance').to_i }.max },
  coverage_cpp_tests: { tests: tests.fetch('tests'), failures: tests.fetch('failures'), disabled: tests.fetch('disabled') },
  global_continuous_2d: { record: 'docs/data/coverage-global-audit-restored74.json',
    sha256: sha.call('docs/data/coverage-global-audit-restored74.json'), lost_certificates: lost.size, gained_certificates: gained.size },
  prior_subset_regression: { record: 'docs/data/coverage-restored74-subset-joint.json', sha256: sha.call('docs/data/coverage-restored74-subset-joint.json') },
  source_body_view_geometry_validation: { record: 'docs/data/geometry-restored74-view-validation.json', sha256: sha.call('docs/data/geometry-restored74-view-validation.json') },
  route_asset_record: { path: 'docs/assets/coverage-route-assets-reproduction.json', sha256: sha.call('docs/assets/coverage-route-assets-reproduction.json') },
  nominal_no_loss_is_not_robust_no_loss: true, actual_execution_verified: false,
  ros_or_simulator_used: false, git_operations_used: false,
  full_coverage: false, E7_pass_claimed: false
}
File.write('docs/assets/coverage-reproduction-checks.json', JSON.pretty_generate(record) + "\n")
puts "Current header #{sha.call(header)}; lost #{lost.size}, gained #{gained.size} continuous certificates"
