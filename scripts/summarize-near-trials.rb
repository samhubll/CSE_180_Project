#!/usr/bin/env ruby
# Independent offline validation only. This reads no older trial logs and never
# supplies simulator truth to the detector, search or coverage route.
require 'csv'
require 'digest'
require 'fileutils'
require 'json'
require 'optparse'

ROOT = File.expand_path('..', __dir__)
SUPPLEMENTARY = %w[dec01_near26_front_a dec01_near26_front_b dec01_near26_front_c
                   dec01_near26_side_a].freeze
BOUNDARY_BATCH = %w[dec01_near26_front_d dec01_near26_front_e dec01_near26_front_f
                   dec01_near26_side_b dec01_near26_side_c dec01_near26_side_d
                   dec01_near26_rear_a dec01_near26_rear_b dec01_near26_rear_c].freeze
# These EXACT saved source images were viewed on December 1. Any new pixel
# content needs a new visual review; a label/aspect alone never certifies it.
VISUALLY_REVIEWED = {
  'f6d1890da3b7cfc14604012917bacede7b10d4e28f3ed08f2a29aded21b7fb23' => 'front',
  '77b7d21a53a9637615432f737532f74f8acad5e81827bbeef7ca04c792d48144' => 'side',
  '270e1dc9730d941f98073327e50b7394b791e1e1b120b7a28a9f12fb3de446df' => 'rear'
}.freeze

def stats(values)
  values = values.compact.sort
  return nil if values.empty?
  n = values.size
  { 'min' => values.first, 'median' => n.odd? ? values[n / 2] :
    (values[n / 2 - 1] + values[n / 2]) / 2.0,
    'p95' => values[(n * 0.95).ceil - 1], 'max' => values.last }
end

def wrap(angle)
  Math.atan2(Math.sin(angle), Math.cos(angle))
end

def rotation(q)
  x, y, z, w = %w[x y z w].map { |key| q.fetch(key, 0).to_f }
  norm = x*x + y*y + z*z + w*w
  raise 'Invalid native quaternion' unless norm.finite? && (norm - 1).abs < 0.01
  [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
   [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
   [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
end

def vector(object)
  %w[x y z].map { |key| object.fetch(key, 0).to_f }
end

def multiply(a, b)
  3.times.map { |i| 3.times.map { |j| 3.times.sum { |k| a[i][k] * b[k][j] } } }
end

def read_native(path)
  # gz -n 1 can still emit more than one JSON line. The captured first pose
  # message is the recorded before/after observation, not a later average.
  JSON.parse(File.foreach(path).find { |line| !line.strip.empty? }).fetch('pose')
end

def geometry(directory)
  before = read_native(File.join(directory, 'robot-before.txt.json'))
  after = read_native(File.join(directory, 'robot-after.txt.json'))
  target_before = read_native(File.join(directory, 'target-before.txt.json'))
  robot = before.find { |entry| entry['name'] == 'turtlebot4' } or raise 'Missing native robot pose'
  robot_after = after.find { |entry| entry['name'] == 'turtlebot4' } or raise 'Missing native robot after pose'
  link = before.find { |entry| entry['name'] == 'oakd_rgb_camera_optical_frame' } or raise 'Missing camera link pose'
  target = target_before.find { |entry| entry['name'] == 'Person 1 - Standing' } or raise 'Missing target pose'
  xyz, xyz_after, target_xyz = [robot, robot_after, target].map { |entry| vector(entry.fetch('position')) }
  r = rotation(robot.fetch('orientation'))
  optical = multiply(r, rotation(link.fetch('orientation')))
  mount = vector(link.fetch('position'))
  camera = 3.times.map { |i| xyz[i] + 3.times.sum { |j| r[i][j] * mount[j] } }
  delta = 3.times.map { |i| target_xyz[i] + (i == 2 ? 1.0 : 0.0) - camera[i] }
  ray = 3.times.map { |i| 3.times.sum { |j| optical[j][i] * delta[j] } }
  uv = ray[2].positive? ? [221.76500407999384 * ray[0] / ray[2] + 160,
                          221.76500407999382 * ray[1] / ray[2] + 120] : nil
  dx, dy = target_xyz[0] - camera[0], target_xyz[1] - camera[1]
  heading = Math.atan2(optical[1][2], optical[0][2])
  target_rotation = rotation(target.fetch('orientation'))
  target_yaw = Math.atan2(target_rotation[1][0], target_rotation[0][0])
  robot_yaw = Math.atan2(r[1][0], r[0][0])
  after_rotation = rotation(robot_after.fetch('orientation'))
  after_yaw = Math.atan2(after_rotation[1][0], after_rotation[0][0])
  { 'target_xyz' => target_xyz, 'target_yaw_rad' => target_yaw,
    'robot_xyz' => xyz, 'camera_xyz' => camera, 'native_target_body_uv' => uv,
    'native_camera_horizontal_range_m' => Math.hypot(dx, dy),
    'native_camera_bearing_deg' => wrap(Math.atan2(dy, dx) - heading) * 180 / Math::PI,
    'native_person_aspect_deg' => wrap(Math.atan2(-dy, -dx) - target_yaw) * 180 / Math::PI,
    'robot_xy_change_m' => Math.hypot(xyz_after[0] - xyz[0], xyz_after[1] - xyz[1]),
    'robot_yaw_change_rad' => wrap(after_yaw - robot_yaw) }
end

options = {
  'trial_root' => File.join(ROOT, 'setup-logs/milestone3/trials'),
  'search_log' => File.join(ROOT, 'setup-logs/final/range-search.log'),
  'detector_log' => File.join(ROOT, 'setup-logs/final/detector.log'),
  'json' => File.join(ROOT, 'setup-logs/final/near-range-audit/summary.json'),
  'csv' => File.join(ROOT, 'docs/data/near-range-trials.csv')
}
OptionParser.new do |parser|
  options.keys.each { |key| parser.on("--#{key.tr('_', '-')} PATH") { |value| options[key] = File.expand_path(value) } }
end.parse!

accepted = Hash.new { |hash, key| hash[key] = [] }
rejected = Hash.new { |hash, key| hash[key] = [] }
File.foreach(options['search_log']) do |line|
  match = /Observation source=(\d+)\.(\d{9}) depth_dt_ms=([-+\d.eE]+) age=([-+\d.eE]+)s support=(\d+)\/(\d+) map=\(([-+\d.eE]+),([-+\d.eE]+),([-+\d.eE]+)\) id=(\d+) images=(\d+) confirmed=(yes|no)/.match(line)
  if match
    source = match[1].to_i * 1_000_000_000 + match[2].to_i
    accepted[source] << { 'source_ns' => source, 'depth_dt_sec' => match[3].to_f / 1000,
                          'age_sim_sec' => match[4].to_f, 'valid_pixels' => match[5].to_i,
                          'roi_pixels' => match[6].to_i, 'xyz' => match[7..9].map(&:to_f),
                          'id' => match[10].to_i, 'images' => match[11].to_i,
                          'confirmed' => match[12] == 'yes' }
  elsif (match = /Localization rejection source=(\d+)\.(\d{9}) reason=(.*)$/.match(line))
    rejected[match[1].to_i * 1_000_000_000 + match[2].to_i] << match[3]
  end
end
performance = Hash.new { |hash, key| hash[key] = [] }
File.foreach(options['detector_log']) do |line|
  next unless line.include?('PERFORMANCE ')
  row = JSON.parse(line.split('PERFORMANCE ', 2)[1])
  performance[row.fetch('source_ns')] << row
end

summaries = Dir.glob(File.join(options['trial_root'], 'dec01_near26_*/images.jsonl')).sort.map do |path|
  directory = File.dirname(path)
  label = File.basename(directory)
  next unless label.match?(/\Adec01_near26_(front|side|rear)_[a-z]\z/)
  rows = File.readlines(path).reject { |line| line.strip.empty? }.map { |line| JSON.parse(line) }
  beginning = rows.find { |row| row['type'] == 'trial_begin' } || {}
  ready = rows.find { |row| row['type'] == 'trial_ready' } || {}
  images = rows.select { |row| row['type'] == 'image' }
  summary = rows.reverse.find { |row| row['type'] == 'trial_summary' } || {}
  actual = geometry(directory)
  uv = actual.fetch('native_target_body_uv')
  recognised = images.select do |row|
    uv && row.fetch('boxes').any? do |box|
      box.fetch('hypotheses').any? { |h| h['class'] == 'person' && h['confidence'] >= 0.5 } &&
        (uv[0] - box['cx']).abs <= box['width'] / 2 && (uv[1] - box['cy']).abs <= box['height'] / 2
    end
  end
  source_set = images.map { |row| row.fetch('source_ns') }
  observed = source_set.flat_map { |source| accepted[source] }
  matched_performance = source_set.flat_map { |source| performance[source] }
  errors = observed.map { |entry| Math.hypot(entry['xyz'][0] - actual['target_xyz'][0], entry['xyz'][1] - actual['target_xyz'][1]) }
  accurate_sources = source_set.select do |source|
    accepted[source].any? { |entry| Math.hypot(entry['xyz'][0] - actual['target_xyz'][0], entry['xyz'][1] - actual['target_xyz'][1]) <= 0.5 }
  end
  usable = recognised.count { |row| accurate_sources.include?(row['source_ns']) }
  snapshots = images.filter_map { |row| row['source_matched_snapshot'] }.map do |snapshot|
    digest = Digest::SHA256.file(snapshot).hexdigest
    { 'path' => snapshot, 'sha256' => digest, 'visually_reviewed_exact_content' => VISUALLY_REVIEWED.key?(digest) }
  end
  boxes = images.flat_map { |row| row['boxes'] }
  settings = {
    'detector_confidence' => matched_performance.map { |row| row['confidence_threshold'] }.uniq,
    'search_confidence' => File.read(File.join(directory, 'search-threshold.txt')).scan(/Double value is: ([-+\d.eE]+)/).flatten.map(&:to_f).uniq,
    'detector_parameter_confidence' => File.read(File.join(directory, 'detector-threshold.txt')).scan(/Double value is: ([-+\d.eE]+)/).flatten.map(&:to_f).uniq,
    'helper_confidence' => beginning['min_confidence'],
    'threads_actual' => matched_performance.map { |row| row['cpu_threads_actual'] }.uniq,
    'inference_shape' => matched_performance.map { |row| row['inference_shape_nchw'] }.uniq,
    'dtype' => matched_performance.map { |row| row['inference_dtype'] }.uniq,
    'requested_inference_size' => matched_performance.map { |row| row['inference_size'] }.uniq,
    'max_rate_hz' => matched_performance.map { |row| row['max_rate_hz'] }.uniq,
    'source_shape' => matched_performance.map { |row| row['source_shape'] }.uniq,
    'model_path' => matched_performance.map { |row| row['model_path'] }.uniq,
    'ultralytics_version' => matched_performance.map { |row| row['ultralytics_version'] }.uniq
  }
  settings_ok = %w[detector_confidence search_confidence detector_parameter_confidence].all? { |key| settings[key] == [0.5] } &&
    settings['helper_confidence'] == 0.5 && settings['threads_actual'] == [1] &&
    settings['requested_inference_size'] == [640] && settings['max_rate_hz'] == [2.0] &&
    settings['source_shape'] == [[240, 320]] && settings['inference_shape'] == [[1, 3, 480, 640]] &&
    settings['dtype'] == ['torch.float32'] && matched_performance.size == images.size
  performance_matches = images.all? do |row|
    entries = performance[row['source_ns']]
    scores = row['boxes'].map { |box| box['hypotheses'].find { |h| h['class'] == 'person' }&.fetch('confidence') }
    entries.size == 1 && entries.first['detection_count'] == row['boxes'].size &&
      entries.first['confidences'] == scores && entries.first['frame_id'] == row['source_frame']
  end
  settings_ok &&= performance_matches
  support_matches = images.all? do |row|
    !accepted[row['source_ns']].empty? && accepted[row['source_ns']].all? do |entry|
      row['boxes'].any? { |box| entry['valid_pixels'] == box['valid_depth_pixels'] && entry['roi_pixels'] == box['roi_pixels'] } &&
        entry['valid_pixels'] >= 25 && entry['valid_pixels'].to_f / entry['roi_pixels'] >= 0.25
    end
  end
  source_matches = images.all? { |row| row['source_rgb_seen'] && row['frame_rejection'].empty? &&
    row['source_frame'] == 'oakd_rgb_camera_optical_frame' && row['rgb_width'] == 320 &&
    row['rgb_height'] == 240 && row['rgb_encoding'] == 'rgb8' && row['depth_encoding'] == '32FC1' &&
    row['latency_sim_sec'].between?(-0.1, 5.0) &&
    row['depth_dt_sec'].is_a?(Numeric) && row['depth_dt_sec'].abs <= 0.02 &&
    row['boxes'].all? { |box| box['header_matches'] && box['localization_rejection'].empty? } }
  warnings = SUPPLEMENTARY.include?(label) ?
    ['An older stationary search process also ran; retain as supplementary only. No single-publisher/marker claim.'] : []
  visual_reviewed = snapshots.size == 2 && snapshots.all? { |snapshot| snapshot['visually_reviewed_exact_content'] }
  unassociated = boxes.count { |box| box.fetch('validation_truth_index', -1) < 0 }
  criterion = summary['complete'] == true && images.size == 10 && source_set.uniq.size == 10 &&
    recognised.size >= 8 && usable >= 8 && observed.any? { |entry| entry['confirmed'] && entry['images'] >= 2 } &&
    support_matches && source_matches && settings_ok && visual_reviewed
  summary.merge(actual).merge(
    'trial' => label, 'aspect' => label.split('_')[2],
    'boundary_batch' => BOUNDARY_BATCH.include?(label), 'setup_warnings' => warnings,
    'numerical_criterion_met' => criterion,
    'eligible_repeated_boundary_trial' => criterion && BOUNDARY_BATCH.include?(label),
    'distinct_sources_verified' => source_set.uniq.size,
    'recognized_images_native_projection' => recognised.size,
    'actual_search_accepted_images' => source_set.count { |source| !accepted[source].empty? },
    'actual_search_observations' => observed.size, 'actual_search_accurate_images' => accurate_sources.size,
    'actual_usable_images' => usable, 'actual_search_error_m' => stats(errors),
    'actual_search_ids' => observed.map { |entry| entry['id'] }.uniq,
    'actual_search_confirmed_images' => source_set.count { |source| accepted[source].any? { |entry| entry['confirmed'] } },
    'actual_search_image_counts' => stats(observed.map { |entry| entry['images'] }),
    'actual_search_rejections' => source_set.flat_map { |source| rejected[source] }.tally,
    'confidence' => stats(boxes.flat_map { |box| box['hypotheses'].select { |h| h['class'] == 'person' }.map { |h| h['confidence'] } }),
    'roi_support_matches_actual_search' => support_matches,
    'source_matching_verified' => source_matches, 'settings_verified' => settings_ok, 'settings' => settings,
    'performance_outputs_match_helper_arrays' => performance_matches,
    'roi_valid_pixels' => stats(boxes.map { |box| box['valid_depth_pixels'] }),
    'roi_total_pixels' => stats(boxes.map { |box| box['roi_pixels'] }),
    'prediction_wall_ms' => stats(matched_performance.map { |row| row['prediction_wall_ms'] }),
    'independent_latency_sim_sec' => stats(images.map { |row| row['latency_sim_sec'] }),
    'map_tf_range_m' => stats(images.map { |row| row['map_tf_horizontal_distance_m'] }),
    'snapshots' => snapshots, 'snapshot_contents_identical' => snapshots.map { |s| s['sha256'] }.uniq.size == 1,
    'visual_review_complete' => visual_reviewed, 'unassociated_boxes' => unassociated,
    'observed_false_positive_boxes' => visual_reviewed && unassociated.zero? ? 0 : nil,
    'visual_condition' => 'One standing person; no shelf occlusion; slight head cropping at image top in front/side/rear; torso, legs and feet visible.',
    'warmup' => ready, 'image_rows' => images, 'actual_search_rows' => observed)
end.compact

all_sources = summaries.flat_map { |summary| summary['image_rows'].map { |row| row['source_ns'] } }
batch = summaries.select { |summary| summary['boundary_batch'] }
batch_complete = BOUNDARY_BATCH.all? { |label| batch.any? { |summary| summary['trial'] == label && summary['eligible_repeated_boundary_trial'] } }
batch_images = batch.flat_map { |summary| summary['image_rows'] }
batch_performance = batch_images.flat_map { |row| performance[row['source_ns']] }
result = {
  'schema_version' => 1, 'scope' => 'December 1 dec01_near26 prefix only; older Gazebo epochs excluded',
  'trial_count' => summaries.size, 'distinct_processed_images' => all_sources.uniq.size,
  'supplementary_trials' => summaries.count { |summary| !summary['boundary_batch'] },
  'boundary_batch_trials' => batch.size, 'required_boundary_labels' => BOUNDARY_BATCH,
  'boundary_batch_pass' => batch_complete, 'trials' => summaries,
  'boundary_batch_metrics' => {
    'processed_images' => batch_images.size,
    'recognized_images' => batch.sum { |summary| summary['recognized_images_native_projection'] },
    'actual_usable_images' => batch.sum { |summary| summary['actual_usable_images'] },
    'independent_latency_sim_sec' => stats(batch_images.map { |row| row['latency_sim_sec'] }),
    'prediction_wall_ms' => stats(batch_performance.map { |row| row['prediction_wall_ms'] }),
    'wall_processing_hz_by_trial' => stats(batch.map { |summary| summary['wall_processing_hz'] })
  },
  'matched_performance_records' => all_sources.flat_map { |source| performance[source] },
  'matched_performance_records_sha256' => Digest::SHA256.hexdigest(JSON.generate(all_sources.sort.flat_map { |source| performance[source] })),
  'search_input' => { 'path' => options['search_log'], 'sha256_at_analysis' => Digest::SHA256.file(options['search_log']).hexdigest },
  'detector_input' => { 'path' => options['detector_log'], 'sha256_at_analysis' => Digest::SHA256.file(options['detector_log']).hexdigest },
  'source_tagged_rejections_outside_trial_windows' => rejected.reject { |source, _| all_sources.include?(source) },
  'confirmation_evidence' => accepted.values.flatten.sort_by { |entry| entry['source_ns'] }.first(2),
  'limits' => 'Small static-scene trials with correlated pixels; no unknown-person, moving-camera, marker-publisher or full-mission guarantee.'
}
FileUtils.mkdir_p(File.dirname(options['json']))
File.write(options['json'], JSON.pretty_generate(result) + "\n")
FileUtils.mkdir_p(File.dirname(options['csv']))
CSV.open(options['csv'], 'w') do |csv|
  csv << %w[trial boundary_batch setup_warning numerical_criterion_met processed recognized actual_search_accepted actual_usable confirmed_images search_ids native_camera_range_m map_tf_range_m bearing_deg aspect_deg confidence_min confidence_median confidence_max roi_valid_min roi_total_min error_min_m error_max_m source_hz wall_hz latency_min_sim_sec latency_median_sim_sec latency_max_sim_sec prediction_min_wall_ms prediction_median_wall_ms prediction_max_wall_ms depth_max_abs_dt_sec source_matching support_matches settings_verified observed_false_positive_boxes robot_xy_change_m visual_condition]
  summaries.each do |summary|
    images = summary['image_rows']
    csv << [summary['trial'], summary['boundary_batch'], summary['setup_warnings'].join(' '), summary['numerical_criterion_met'],
            summary['distinct_sources_verified'], summary['recognized_images_native_projection'], summary['actual_search_accepted_images'],
            summary['actual_usable_images'], summary['actual_search_confirmed_images'], summary['actual_search_ids'].join('/'),
            summary['native_camera_horizontal_range_m'], summary.dig('map_tf_range_m', 'median'),
            summary['native_camera_bearing_deg'], summary['native_person_aspect_deg'],
            *%w[min median max].map { |key| summary.dig('confidence', key) },
            summary.dig('roi_valid_pixels', 'min'), summary.dig('roi_total_pixels', 'min'),
            summary.dig('actual_search_error_m', 'min'), summary.dig('actual_search_error_m', 'max'),
            summary['source_processing_hz'], summary['wall_processing_hz'],
            *%w[min median max].map { |key| summary.dig('independent_latency_sim_sec', key) },
            *%w[min median max].map { |key| summary.dig('prediction_wall_ms', key) },
            images.filter_map { |row| row['depth_dt_sec']&.abs }.max,
            summary['source_matching_verified'], summary['roi_support_matches_actual_search'], summary['settings_verified'],
            summary['observed_false_positive_boxes'], summary['robot_xy_change_m'], summary['visual_condition']]
  end
end
puts "Wrote #{summaries.size} near-range trials / #{all_sources.uniq.size} distinct source images."
puts "Repeated post-cleanup boundary batch: #{batch_complete ? 'PASS' : 'INCOMPLETE'} (#{batch.size}/9 trials present)."
puts options['json']
puts options['csv']
exit(batch_complete ? 0 : 1)
