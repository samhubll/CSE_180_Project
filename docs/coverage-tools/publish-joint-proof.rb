#!/usr/bin/env ruby
# Retain a bounded, conditional geometry audit; no acceptance PASS is inferred.
require 'csv'
require 'digest'
require 'fileutils'
require 'json'
abort 'usage: publish-joint-proof.rb CURRENT_RUN BASELINE05_RUN MATH_RUN ASSET_DIR' unless ARGV.size == 4
current, baseline, math, output = ARGV.map { |path| File.expand_path(path) }
FileUtils.mkdir_p(output)
repo = File.expand_path('../..', __dir__)
records = {}
{'current_wp5_xy03' => current, 'baseline_wp5_xy05' => baseline}.each do |id, path|
  summary = JSON.parse(File.read(File.join(path, 'summary.json')))
  summary.delete('wall_seconds')
  leaves = CSV.read(File.join(path, 'leaves.csv'), headers: true)
  summary.fetch('results').each do |body|
    selected = leaves.select { |row| row['body'] == body.fetch('body') }
    raise 'Leaf count differs' unless selected.size == body.fetch('leaves')
    area = selected.sum { |row| Float(row.fetch('area_m2')) }
    raise 'Leaf area does not partition selected cells' unless (area - body.fetch('initial_area_m2')).abs < 1e-10
    unresolved = selected.select { |row| row['state'] == 'unresolved' }
    body['unresolved_leaf_center_x_bounds_m'] = unresolved.map { |row| Float(row['center_x_m']) }.minmax
    body['unresolved_leaf_center_y_bounds_m'] = unresolved.map { |row| Float(row['center_y_m']) }.minmax
  end
  summary['leaf_csv_sha256'] = Digest::SHA256.file(File.join(path, 'leaves.csv')).hexdigest
  records[id] = summary
end
checks = JSON.parse(File.read(File.join(math, 'math-checks.json')))
raise 'Geometry corroboration checks did not pass' unless checks['all_samples_pass']
raise 'Body fixtures differ between profiles' unless records.values.map { |row| row.fetch('body_fixture') }.uniq.size == 1
FileUtils.cp(File.join(current, 'leaves.csv'), File.join(output, 'coverage-joint-cell-leaves.csv'))
sources = %w[search/include/search/coverage_plan.hpp docs/coverage-tools/baseline73-xy05/search/coverage_plan.hpp docs/coverage-tools/body-occupancy.cpp docs/coverage-tools/joint-cell-proof.cpp docs/coverage-tools/joint-cell-proof-tests.cpp docs/coverage-tools/publish-joint-proof.rb docs/assets/coverage-body-cell-classification.csv docs/assets/coverage-body-source-summary.json]
record = {'scope' => 'Conditional fixed-source collision-model audit of the original map-only missed native cells',
  'full_coverage' => false, 'E7_pass_claimed' => false,
  'current_and_historical_profiles' => records, 'corroboration_checks' => checks,
  'source_sha256' => sources.to_h { |path| [path, Digest::SHA256.file(File.join(repo, path)).hexdigest] },
  'continuous_bounds' => {'camera_rear_offset_m' => 0.0596,
    'camera_origin_enclosing_disk_m' => 'xy_gate + 2*0.0596*sin(10 degrees / 2)',
    'camera_disk_polygon_sides' => 128, 'polygon_is_circumscribed' => true,
    'target_cell_full_side_m' => 0.03, 'body_yaw_interval_degrees' => 1,
    'maximum_adaptive_depth' => 10, 'minimum_radial_range_m' => 2.7,
    'maximum_radial_range_m' => 8.0, 'minimum_optical_depth_m' => 2.611,
    'horizontal_fov_rad' => 1.25, 'heading_error_rad' => Math::PI / 18},
  'limitations' => ['Only the two pinned source collision bodies, fixed-source warehouse and declared geometry/calibration.',
    'Audit covers remaining map-only missed cells after body exclusions, not a continuous visibility proof for all previously visible map cells.',
    'The ten exterior candidate cells remain explicit and unassessed by the interior joint proof.',
    'Collision meshes may differ from rendering; no recognition, valid central-ROI depth, image framing, accuracy or actual mission result is certified.',
    'Visible-first allocation is a proof partition, not a measurement of physically occupiable area.',
    'Live scene and actual image-time pose evidence remain required; generic map coverage stays partial.']}
File.write(File.join(output, 'coverage-joint-cell-summary.json'), JSON.pretty_generate(record) + "\n")
puts 'Saved conditional geometry summaries and current proof leaves; full_coverage:false, E7 remains pending.'
