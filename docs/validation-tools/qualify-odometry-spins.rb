#!/usr/bin/env ruby
# Offline diagnostic only. Reads existing source-time CSVs; never contacts ROS.
require 'csv'
require 'digest'
require 'json'

abort "Usage: #{$PROGRAM_NAME} CAPTURE_DIRECTORY OUTPUT_JSON" unless ARGV.size == 2
capture = File.expand_path(ARGV[0])
output = File.expand_path(ARGV[1])
abort 'Output already exists' if File.exist?(output)
analysis_path = File.join(capture, 'analysis.json')
analysis = JSON.parse(File.read(analysis_path))
context = analysis.fetch('source_context_identity')
abort 'Invalid source context' unless context.match?(/\A[0-9a-f]{64}\z/)
wrap = ->(angle) { Math.atan2(Math.sin(angle), Math.cos(angle)) }
median = lambda do |values|
  sorted = values.sort
  middle = sorted.size / 2
  sorted.size.odd? ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2.0
end
rows = CSV.read(analysis_path + '.odom.csv', headers: true).map do |row|
  row.to_h.transform_values { |value| Float(value) rescue value }
end
abort 'Missing or unordered odometry comparison rows' if rows.empty? ||
  rows.each_cons(2).any? { |a, b| b.fetch('source_ns') <= a.fetch('source_ns') }

# Fixed exploratory windows and stop criteria, chosen before this calculation.
# These were not predeclared before the original motion experiment.
window_stats = lambda do |window|
  return nil if window.size < 2
  speeds = window.each_cons(2).map do |a, b|
    dt = (b.fetch('source_ns') - a.fetch('source_ns')) * 1e-9
    [Math.hypot(b.fetch('native_x') - a.fetch('native_x'),
                b.fetch('native_y') - a.fetch('native_y')) / dt,
     wrap.call(b.fetch('native_yaw') - a.fetch('native_yaw')).abs / dt,
     wrap.call(b.fetch('aligned_odom_yaw') - a.fetch('aligned_odom_yaw')).abs / dt]
  end
  anchor = window.first
  {
    first_source_ns: anchor.fetch('source_ns').to_i,
    last_source_ns: window.last.fetch('source_ns').to_i,
    samples: window.size,
    span_sim_sec: (window.last.fetch('source_ns') - anchor.fetch('source_ns')) * 1e-9,
    max_native_speed_mps: speeds.map(&:first).max,
    max_native_yaw_speed_radps: speeds.map { |s| s[1] }.max,
    max_odom_yaw_speed_radps: speeds.map { |s| s[2] }.max,
    native_median_yaw: anchor.fetch('native_yaw') +
      median.call(window.map { |r| wrap.call(r.fetch('native_yaw') - anchor.fetch('native_yaw')) }),
    odom_median_yaw: anchor.fetch('aligned_odom_yaw') +
      median.call(window.map { |r| wrap.call(r.fetch('aligned_odom_yaw') - anchor.fetch('aligned_odom_yaw')) })
  }
end
spins = analysis.fetch('action_windows').select do |window|
  window.fetch('action') == 'spin' && window.fetch('closed_window')
end.map do |window|
  start_ns, end_ns = window.values_at('start_sim_ns', 'end_sim_ns')
  before = window_stats.call(rows.select { |r| r['source_ns'].between?(start_ns - 800_000_000, start_ns - 200_000_000) })
  after = window_stats.call(rows.select { |r| r['source_ns'].between?(end_ns + 200_000_000, end_ns + 800_000_000) })
  qualified = [before, after].all? do |s|
    s && s[:samples] >= 10 && s[:span_sim_sec] >= 0.5 &&
      s[:max_native_speed_mps] < 0.002 && s[:max_native_yaw_speed_radps] < 0.01 &&
      s[:max_odom_yaw_speed_radps] < 0.01
  end
  native_delta = before && after && wrap.call(after[:native_median_yaw] - before[:native_median_yaw])
  odom_delta = before && after && wrap.call(after[:odom_median_yaw] - before[:odom_median_yaw])
  {start_sim_ns: start_ns, end_sim_ns: end_ns, before: before, after: after,
   stationary_qualified: qualified, native_delta_rad: native_delta, odom_delta_rad: odom_delta,
   odom_over_native: native_delta && native_delta.abs > 1e-6 ? odom_delta / native_delta : nil}
end
ratios = spins.select { |s| s[:stationary_qualified] }.filter_map { |s| s[:odom_over_native] }
amcl = CSV.read(analysis_path + '.amcl.csv', headers: true).map do |row|
  row.to_h.transform_values { |value| Float(value) rescue value }
end
worst = amcl.max_by { |row| row.fetch('horizontal_error_m') }
worst['map_minus_native_x'] = worst.fetch('map_x') - worst.fetch('native_x')
worst['map_minus_native_y'] = worst.fetch('map_y') - worst.fetch('native_y')
scan_quality = File.foreach(File.join(capture, 'mission.json.events.jsonl')).filter_map do |line|
  event = JSON.parse(line)
  event if event['event'] == 'scan_map_quality'
end.min_by { |event| (event.fetch('source_ns') - worst.fetch('source_ns')).abs }
project = File.expand_path('../..', __dir__)
evidence = %w[analysis.json analysis.json.odom.csv analysis.json.amcl.csv manifest.json
              odometry.json native-poses.jsonl source-poses.json mission.json.events.jsonl params.yaml]
evidence = evidence.map { |name| File.join(capture, name) } +
  [__FILE__, File.join(__dir__, 'odometry_analysis.cpp'),
   '/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/create3.urdf.xacro',
   '/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/wheel.urdf.xacro',
   '/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/caster.urdf.xacro',
   '/opt/ros/jazzy/share/nav2_minimal_tb4_sim/configs/tb4_bridge.yaml',
   '/opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds/warehouse.sdf',
   '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm',
   '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml',
   '/MRTP/MRTP/src/navigation/src/navigation.cpp',
   File.join(project, 'search/src/localization_quality.cpp')]
result = {
  scope: 'Exploratory offline diagnostics from one run; no parameter tuning or acceptance PASS',
  source_context_identity: context, capture_directory: capture,
  criterion_predeclared_before_original_motion: false,
  selection: {before_action_start_sim_sec: [-0.8, -0.2], after_action_end_sim_sec: [0.2, 0.8],
              minimum_samples_per_window: 10, minimum_span_sim_sec: 0.5,
              max_native_speed_mps_exclusive: 0.002, max_native_yaw_speed_radps_exclusive: 0.01,
              max_odom_yaw_speed_radps_exclusive: 0.01,
              yaw_statistic: 'Conventional median of shortest-arc offsets from first window yaw'},
  input_and_code_hashes: evidence.map { |path| {path: path, bytes: File.size(path), sha256: Digest::SHA256.file(path).hexdigest} },
  spins: spins, qualified_spins: ratios.size,
  odom_over_native_ratio: {minimum: ratios.min, median: ratios.empty? ? nil : median.call(ratios), maximum: ratios.max},
  worst_direct_map_world: worst,
  nearest_logged_scan_quality: scan_quality,
  scan_to_worst_pose_source_delta_sim_sec: (scan_quality.fetch('source_ns') - worst.fetch('source_ns')) * 1e-9,
  actual_calibration_or_noise_fit_performed: false, mission_pass_claimed: false
}
File.write(output, JSON.pretty_generate(result) + "\n")
puts JSON.generate(result.slice(:qualified_spins, :odom_over_native_ratio))
