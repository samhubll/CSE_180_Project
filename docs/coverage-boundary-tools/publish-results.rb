#!/usr/bin/env ruby
# Convert one offline run to the four concise, deterministic review artifacts.
require 'csv'
require 'digest'
require 'fileutils'
require 'json'
abort 'usage: publish-results.rb RUN_DIRECTORY ASSET_DIRECTORY' unless ARGV.size == 2
run_dir, asset_dir = ARGV.map { |path| File.expand_path(path) }
FileUtils.mkdir_p(asset_dir)
repo = File.expand_path('../..', __dir__)
columns = CSV.read(File.join(run_dir, 'gap-continuous-columns.csv'), headers: true)
free = columns.select { |row| row[2] == '1' }
inside = free.select { |row| row[5] == '1' }
fixed = JSON.parse(File.read(File.join(__dir__, 'fixed-includes.json')))
summary = JSON.parse(File.read(File.join(run_dir, 'summary.json')))
summary['continuous_vertical_segment'] = {
  'z_min_m' => 0.02, 'z_max_m' => 1.8,
  'intersects_fixed_collision' => columns.size - free.size,
  'clear_of_fixed_collision' => free.size,
  'clear_inside_outer_xy_bounds' => inside.size,
  'clear_outside_outer_xy_bounds' => free.size - inside.size,
  'inside_horizontal_clearance_m' => inside.map { |row| row[3].to_f }.minmax,
  'note' => 'Declared geometric slab; not a universal person height or radius. Cell centers do not establish whole-cell areas.'
}
summary['largest_clear_internal_witness'] = inside.max_by { |row| row[3].to_f }.to_h
summary['full_coverage'] = false
summary['interpretation'] = 'Not all mapped-boundary misses are physical walls/shelves. Open fixed-source floor exists among them; map clearance cannot justify excluding every residual. Separate conservative LOS results retain unresolved centers.'
summary['source_identity'] = {
  'original_world_sha256' => fixed.fetch('source_world_sha256'),
  'fixed_includes_sha256' => Digest::SHA256.file(File.join(__dir__, 'fixed-includes.json')).hexdigest,
  'map_pgm_sha256' => Digest::SHA256.file('/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm').hexdigest,
  'map_yaml_sha256' => Digest::SHA256.file('/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml').hexdigest,
  'native_gaps_sha256' => Digest::SHA256.file(File.join(repo, 'docs/assets/coverage-fine-gaps.csv')).hexdigest,
  'frozen_route_sha256' => Digest::SHA256.file(File.join(repo, 'search/include/search/coverage_plan.hpp')).hexdigest,
  'static_model_sdfs_and_meshes' => 'docs/coverage-boundary-tools/source-sha256.txt'
}

# Independently check every audited point against the fixed course PGM.
pgm = File.binread('/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm')
position = 0
read_token = lambda do
  loop do
    position += 1 while pgm.getbyte(position)&.<=(32)
    if pgm.getbyte(position) == 35
      position = pgm.index("\n", position) + 1
    else
      break
    end
  end
  start = position
  position += 1 while pgm.getbyte(position)&.>(32)
  pgm.byteslice(start, position - start)
end
raise 'Expected P5 map' unless read_token.call == 'P5'
width, height = read_token.call.to_i, read_token.call.to_i
raise 'Unexpected course grid' unless width == 1006 && height == 1674 && read_token.call == '255'
position += 1
pixels = pgm.byteslice(position, width * height)
columns.each do |row|
  x, y = row[0].to_f, row[1].to_f
  cell_x = ((x + 15.1) / 0.03).floor
  cell_y = height - 1 - ((y + 25) / 0.03).floor
  raise 'Non-free gap input' unless pixels.getbyte(cell_y * width + cell_x) > 229
  center_x = -15.1 + (cell_x + 0.5) * 0.03
  center_y = -25 + (height - cell_y - 0.5) * 0.03
  raise 'Input is not a native cell center' unless (x - center_x).abs < 1e-9 && (y - center_y).abs < 1e-9
end
summary['native_free_cell_center_checks'] = columns.size
witness_x, witness_y = -3.625, 12.395
witness_cell_x = ((witness_x + 15.1) / 0.03).floor
witness_cell_y = height - 1 - ((witness_y + 25) / 0.03).floor
nearest = nil
(-20..20).each do |dy|
  (-20..20).each do |dx|
    cell_x, cell_y = witness_cell_x + dx, witness_cell_y + dy
    next unless cell_x.between?(0, width - 1) && cell_y.between?(0, height - 1)
    pixel = pixels.getbyte(cell_y * width + cell_x)
    next if pixel > 229
    x = -15.1 + (cell_x + 0.5) * 0.03
    y = -25 + (height - cell_y - 0.5) * 0.03
    clearance = Math.hypot([0, (witness_x - x).abs - 0.015].max,
                          [0, (witness_y - y).abs - 0.015].max)
    nearest = [clearance, x, y, pixel] if nearest.nil? || clearance < nearest[0]
  end
end
summary['map_shadow_witness'] = {
  'x_m' => witness_x, 'y_m' => witness_y,
  'free_pixel' => pixels.getbyte(witness_cell_y * width + witness_cell_x),
  'nearest_blocked_cell_center_m' => nearest[1, 2],
  'nearest_blocked_pixel' => nearest[3], 'exact_map_clearance_m' => nearest[0],
  'note' => 'The nearby map shadow has no corresponding fixed collision boundary; the pallet include in the source world is commented out.'
}
File.write(File.join(asset_dir, 'boundary-audit-summary.json'), JSON.pretty_generate(summary) + "\n")

rows = CSV.read(File.join(run_dir, 'physical-los-witnesses.csv'), headers: true)
raise 'Physical LOS target mismatch' unless rows.size == free.size
los = JSON.parse(File.read(File.join(run_dir, 'physical-los-summary.json')))
los.delete('wall_seconds')
internal = rows.select { |row| row[2] == '1' }
los['internal_nominal_miss_max_slab_horizontal_clearance_m'] = internal.select { |row| row[4] == '0' }.map { |row| row[3].to_f }.max
los['internal_fixed_27_miss_max_slab_horizontal_clearance_m'] = internal.select { |row| row[7] == '0' }.map { |row| row[3].to_f }.max
los['internal_clearance_at_least_0_20_m'] = {
  'targets' => internal.count { |row| row[3].to_f >= 0.2 },
  'nominal_visible' => internal.count { |row| row[3].to_f >= 0.2 && row[4] == '1' },
  'fixed_27_visible' => internal.count { |row| row[3].to_f >= 0.2 && row[7] == '1' },
  'note' => 'Diagnostic threshold only; no target excluded and no universal body radius assumed.'
}
los['open_map_shadow_witness'] = rows.find { |row| row[0].to_f == -3.625 && row[1].to_f == 12.395 }.to_h
los['position_probes'] = 'Center plus eight own boundary directions k*pi/4, k=0..7, at the waypoint stored xy tolerance.'
los['yaw_probes_rad'] = [-Math::PI / 18, 0, Math::PI / 18]
los['required_fixed_witness'] = 'One unchanged waypoint and intended heading per target must pass every one of its 27 pose/yaw combinations.'
los['camera_rear_offset_m'] = 0.0596
los['radial_range_m'] = [2.7, 8]
los['minimum_optical_axis_depth_m'] = 2.611
los['horizontal_fov_rad'] = 1.25
los['frozen_route_sha256'] = summary['source_identity']['frozen_route_sha256']
File.write(File.join(asset_dir, 'boundary-audit-physical-los-summary.json'), JSON.pretty_generate(los) + "\n")
FileUtils.cp(File.join(run_dir, 'physical-los-witnesses.csv'), File.join(asset_dir, 'boundary-audit-witnesses.csv'))
FileUtils.cp(File.join(run_dir, 'physical-los-misses.csv'), File.join(asset_dir, 'boundary-audit-misses.csv'))
puts "native_centers=#{columns.size} clear_columns=#{free.size} nominal_los=#{los['nominal_visible']} fixed27_los=#{los['fixed_27_visible']} unresolved=#{los['fixed_27_misses']}"
