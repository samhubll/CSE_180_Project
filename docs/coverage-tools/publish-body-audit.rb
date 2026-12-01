#!/usr/bin/env ruby
# Concise source-body validation evidence; never used by the search node.
require 'csv'
require 'digest'
require 'fileutils'
require 'json'
abort 'usage: publish-body-audit.rb POINT_RUN CELL_RUN PHYSICAL_LOS.csv NATIVE_GAPS.csv ASSET_DIR' unless ARGV.size == 5
point_dir, cell_dir, los_path, gaps_path, output = ARGV.map { |path| File.expand_path(path) }
FileUtils.mkdir_p(output)
point = JSON.parse(File.read(File.join(point_dir, 'summary.json')))
cell = JSON.parse(File.read(File.join(cell_dir, 'summary.json')))
raise 'Expected distinct center and enclosing-cell modes' unless point['cell_position_radius_m'] == 0 &&
  (cell['cell_position_radius_m'] - 0.015 * Math.sqrt(2)).abs < 1e-12
raise 'Body fixtures differ' unless point['body_fixture'] == cell['body_fixture']
cell['body_fixture'].fetch('bodies').each do |body|
  raise 'Source SDF changed' unless Digest::SHA256.file(body.fetch('model_sdf')).hexdigest == body.fetch('model_sdf_sha256')
  next unless body['type'] == 'mesh'
  raise 'Source mesh changed' unless Digest::SHA256.file(body.fetch('path')).hexdigest == body.fetch('mesh_sha256')
end
key = ->(row) { row.values_at(0, 1).map { |value| Float(value).round(6) } }
los = {}
CSV.foreach(los_path, headers: true) { |row| los[key.call(row)] = row }
gaps = CSV.read(gaps_path, headers: true)
raise 'Target count mismatch' unless [point['input_targets'], cell['input_targets']] == [gaps.size, gaps.size]
classification = {}
body_results = cell.fetch('results').map do |result|
  name = result.fetch('body')
  rows = CSV.read(File.join(cell_dir, name + '.csv'), headers: true)
  raise 'Body row mismatch' unless rows.size == gaps.size
  internal = rows.select { |row| row['internal'] == '1' }
  potential = internal.reject { |row| row['all_yaws_proven_collision'] == '1' }
  unresolved = potential.reject { |row| los[key.call(row)]&.fetch('fixed_27_visible') == '1' }
  rows.each do |row|
    classification[key.call(row)] ||= { x: row[0], y: row[1], internal: row['internal'] }
    classification[key.call(row)][name] = row
  end
  result.merge('internal_cells_not_excluded' => potential.size,
    'not_excluded_internal_cell_centers_without_fixed27_los' => unresolved.size,
    'note' => 'A witness at a cell center does not certify sight throughout that cell.')
end
names = cell.fetch('results').map { |row| row.fetch('body') }
CSV.open(File.join(output, 'coverage-body-cell-classification.csv'), 'w') do |csv|
  csv << %w[x_m y_m internal] + names.flat_map { |name| [name + '_whole_cell_collision', name + '_certified_yaw_intervals'] } +
    %w[center_fixed27_los center_waypoint center_heading]
  classification.each do |coordinates, row|
    view = los[coordinates]
    csv << [row[:x], row[:y], row[:internal]] + names.flat_map { |name| [row[name]['all_yaws_proven_collision'], row[name]['certified_yaw_intervals']] } +
      [view&.fetch('fixed_27_visible'), view&.fetch('fixed_waypoint'), view&.fetch('fixed_heading')]
  end
end
repo = File.expand_path('../..', __dir__)
sources = %w[search/include/search/coverage_plan.hpp docs/coverage-tools/body-occupancy.cpp docs/coverage-tools/extract-body-fixtures.rb docs/coverage-tools/publish-body-audit.rb docs/coverage-boundary-tools/geometry.hpp]
summary = {'scope' => 'Offline, model-specific source-body collision and finite center visibility only',
  'native_gap_centers' => gaps.size, 'full_coverage' => false, 'E7_pass_claimed' => false,
  'point_center_results' => point.fetch('results'), 'whole_cell_results' => body_results,
  'body_fixture' => cell.fetch('body_fixture'), 'cell_position_radius_m' => cell.fetch('cell_position_radius_m'),
  'yaw_spacing_degrees' => 1, 'yaw_half_interval_degrees' => 0.5,
  'source_sha256' => sources.to_h { |path| [path, Digest::SHA256.file(File.join(repo, path)).hexdigest] },
  'input_sha256' => [los_path, gaps_path].to_h { |path| [File.basename(path), Digest::SHA256.file(path).hexdigest] },
  'raw_summary_sha256' => {'point' => Digest::SHA256.file(File.join(point_dir, 'summary.json')).hexdigest,
    'cell' => Digest::SHA256.file(File.join(cell_dir, 'summary.json')).hexdigest},
  'classification_sha256' => Digest::SHA256.file(File.join(output, 'coverage-body-cell-classification.csv')).hexdigest,
  'limitations' => ['No universal human-radius assumption; only the two pinned source collision bodies at z=0.',
    'Collision exclusion covers complete native-cell root translations and all yaw intervals under the stated model.',
    'Remaining center witnesses are finite pose checks, not continuous target-cell LOS, full-body framing, recognition or live execution.',
    'Exterior cells remain explicit; no original known-free map denominator is removed.',
    'Actual source geometry, calibration, map and source-image pose assumptions require separate live verification.']}
File.write(File.join(output, 'coverage-body-source-summary.json'), JSON.pretty_generate(summary) + "\n")
puts JSON.pretty_generate(summary.slice('native_gap_centers', 'point_center_results', 'whole_cell_results', 'full_coverage'))
