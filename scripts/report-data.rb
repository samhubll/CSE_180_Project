#!/usr/bin/env ruby
# Offline report generation from actual, independently scored full-run data.
require 'digest'
require 'fileutils'
require 'json'
require 'open3'
require 'time'
require_relative 'acceptance-results'

def tex(value)
  substitutions = { '\\' => '\\textbackslash{}', '{' => '\\{', '}' => '\\}',
                    '%' => '\\%', '$' => '\\$', '&' => '\\&', '#' => '\\#',
                    '_' => '\\_', '^' => '\\textasciicircum{}', '~' => '\\textasciitilde{}' }
  value.to_s.gsub(/[\\{}%$&#_^~]/) { |character| substitutions.fetch(character) }
end

def finite(value)
  value.is_a?(Numeric) && value.finite?
end

def number(value, places = 3)
  raise "Missing/nonfinite report measurement: #{value.inspect}" unless finite(value)
  format("%.#{places}f", value)
end

def coordinate(row)
  "(#{number(row.fetch('x'), 2)}, #{number(row.fetch('y'), 2)})"
end

def read_report_json(path)
  value = JSON.parse(File.read(path))
  raise "Expected a JSON object: #{path}" unless value.is_a?(Hash)
  value
end

def macro(name, text)
  "\\newcommand{\\#{name}}{#{text}}\n"
end

begin
  synthetic = ARGV.delete('--synthetic-layout')
  raise 'Usage: report-data.rb [--synthetic-layout] FULL.json SCORE.json ENV.json COVERAGE.json OUTPUT_DIR' unless ARGV.size == 5
  mission_path, score_path, environment_path, coverage_path, output_dir = ARGV.map { |path| File.expand_path(path) }
  inputs = [mission_path, score_path, environment_path, coverage_path]
  mission, score, environment, coverage = inputs.map { |path| read_report_json(path) }
  fixtures = [mission, score, environment, coverage].map { |row| row['synthetic_layout_fixture'] == true }
  raise 'Synthetic layout needs all four explicit fixture flags' if synthetic && !fixtures.all?
  raise 'Synthetic fixtures cannot generate a final report' if !synthetic && fixtures.any?
  raise 'Layout fixtures may only write below /tmp/' if synthetic && !output_dir.start_with?('/tmp/')
  raise 'A smoke/subset result is not a full-mission report' unless mission['mode'] == 'full'
  raise 'Missing actual mission status' unless %w[completed failed cancelled incomplete].include?(mission['status'])
  raise 'The assignment report needs the default-world scorer' unless score['scenario_id'] == 'default-world'
  identity = mission.fetch('source_identity')
  raise 'Missing source identity' unless identity.match?(/\A[0-9a-f]{64}\z/)
  raise 'Score/environment source identity mismatch' unless [score, environment].all? { |row| row['source_identity'] == identity }
  raise 'Evidence differs from the current source/configuration; rebuild and repeat affected checks' unless synthetic || source_identity == identity
  raise 'Coverage source identity mismatch' if coverage['source_identity'] && coverage['source_identity'] != identity
  if !synthetic || score['mission_path']
    reference = score.fetch('mission_path')
    candidates = [File.expand_path(reference), File.expand_path(reference, File.dirname(score_path)),
                  File.expand_path(reference, ROOT)].select { |path| File.file?(path) }
    raise 'Score belongs to a different or unresolved full-mission artifact' unless candidates.any? { |path| File.realpath(path) == File.realpath(mission_path) }
  end
  raise 'Missing final people array' unless mission['people'].is_a?(Array)
  %w[matches misses extra_confirmed_tracks invalid_estimates].each do |key|
    raise "Missing scorer array #{key}" unless score[key].is_a?(Array)
  end
  raise 'Scorer estimate count differs from mission' unless score['estimate_count'] == mission['people'].size
  raise 'Report cannot loosen horizontal scoring' unless finite(score['horizontal_tolerance_m']) && score['horizontal_tolerance_m'] <= 0.5
  raise 'Report needs two-distinct-image confirmation' unless score['minimum_distinct_images'].is_a?(Integer) && score['minimum_distinct_images'] >= 2
  raise 'Coverage route differs from the executed compiled route' unless coverage['waypoints'] == mission['waypoints_required']
  raise 'Required views differ from the full eight-heading route' unless mission['views_required'] == coverage['waypoints'] * 8
  %w[minimum_range_m maximum_range_m sample_spacing_m].each { |key| number(coverage.fetch(key)) }
  %w[all_known_free reachable_safe].each do |key|
    row = coverage.fetch(key)
    raise "Invalid coverage denominator #{key}" unless row['total'].is_a?(Integer) && row['total'].positive? && row['visible'].is_a?(Integer) && row['visible'].between?(0, row['total'])
    number(row.fetch('gap_area_m2'))
  end
  calibration = environment.fetch('calibration')
  k = calibration.fetch('k')
  raise 'Need actual nine-element camera calibration' unless k.is_a?(Array) && k.size == 9 && k.all? { |v| finite(v) }
  rgb = environment.fetch('rgb')
  depth = environment.fetch('depth')
  raise 'Missing observed image metadata' unless [rgb, depth].all? { |row| %w[width height encoding frame].all? { |key| row.key?(key) } }
  detector = environment.fetch('node_parameters').fetch('/person_detector').fetch('values')
  search = environment.fetch('node_parameters').fetch('/search').fetch('values')
  raise 'Need observed detector/search matching thresholds' unless detector['confidence_threshold'] == search['min_confidence']
  number(detector.fetch('confidence_threshold'))
  topic = environment.fetch('configured_amcl_topic')
  endpoint = environment.fetch('amcl_publishers').first
  raise 'Missing observed AMCL endpoint/QoS' unless endpoint
  processed = environment.fetch('streams').fetch('processed')
  age = environment.fetch('arrival_age_sim_sec')
  if processed.fetch('count').positive?
    rate = "#{number(processed.fetch('source_span_sim_hz'))} source Hz / #{number(processed.fetch('wall_hz'))} wall Hz"
    latency = "#{number(age.fetch('median'))} / #{number(age.fetch('p95'))} / #{number(age.fetch('maximum'))} simulated s (median / p95 / maximum)"
  else
    rate = 'No processed arrays were received in this probe window'
    latency = 'No arrival-age sample was received in this probe window'
  end
  rows = []
  score['matches'].each do |match|
    truth, estimate = match.fetch('truth'), match.fetch('estimate')
    rows << [tex(truth.fetch('id', truth.fetch('model', 'person'))) + " / ID #{tex(estimate.fetch('id'))}", tex(coordinate(truth)),
             tex(coordinate(estimate)), number(match.fetch('horizontal_error_m')),
             estimate.fetch('observations').to_s, 'matched']
  end
  score['misses'].each do |truth|
    rows << [tex(truth.fetch('id', truth.fetch('model', 'person'))), tex(coordinate(truth)),
             '---', '---', '---', '\\textbf{MISS}']
  end
  score['extra_confirmed_tracks'].first(6).each do |estimate|
    rows << ["extra ID #{tex(estimate.fetch('id'))}", '---', tex(coordinate(estimate)),
             '---', estimate.fetch('observations').to_s, '\\textbf{EXTRA}']
  end
  rows << ['No scored person rows', '---', '---', '---', '---', 'unverified'] if rows.empty?
  table = rows.map { |row| row.join(' & ') + ' \\\\' }.join("\n")
  required = mission.fetch('views_required')
  completed = mission.fetch('views_completed')
  raise 'Invalid actual view counts' unless [required, completed].all? { |v| v.is_a?(Integer) && v >= 0 } && completed <= required
  remaining = required - completed
  home = mission.fetch('home')
  returned = mission.fetch('return')
  home_text = if mission['home_recorded']
                "#{tex(coordinate(home))}, yaw #{number(home.fetch('yaw'))} rad"
              else
                'Home was not recorded; readiness did not reach that state'
              end
  return_text = if finite(returned['xy_error']) && returned['xy_error'] >= 0 && finite(returned['yaw_error']) && returned['yaw_error'] >= 0
                  "#{number(returned['xy_error'])} m / #{number(returned['yaw_error'])} rad; action #{tex(returned.fetch('action_result'))}"
                else
                  "Not verified; action #{tex(returned.fetch('action_result', 'unrecorded'))}"
                end
  all, safe = coverage.fetch('all_known_free'), coverage.fetch('reachable_safe')
  coverage_text = "#{number(100.0 * all['visible'] / all['total'], 4)}\\% of all known-free cell centers; #{number(all['gap_area_m2'], 4)} m$^2$ missed. " \
                  "Reachable safe floor: #{number(100.0 * safe['visible'] / safe['total'], 4)}\\%; #{number(safe['gap_area_m2'], 4)} m$^2$ missed."
  gate_pass = score['pass'] == true && mission['status'] == 'completed'
  status = synthetic ? 'SYNTHETIC LAYOUT -- NOT VALIDATION' : (gate_pass ? 'Default full-mission scoring passed' : 'DEFAULT FULL-MISSION RESULT: FAILED / INCOMPLETE')
  macros = {
    'ReportStatus' => tex(status), 'ReportSource' => tex(identity[0, 20]),
    'ReportScenario' => tex(score['scenario_id']), 'ReportMissionStatus' => tex(mission['status']),
    'ReportReason' => tex(mission.fetch('reason')), 'ReportRows' => table,
    'ReportViewCounts' => "#{completed}/#{required}; #{remaining} required views uncompleted; #{mission.fetch('missed_views', []).size} explicit missed-view records",
    'ReportWallDuration' => number(mission.fetch('wall_duration'), 2),
    'ReportSimDuration' => number(mission.fetch('sim_duration'), 2),
    'ReportHome' => home_text, 'ReportReturn' => return_text,
    'ReportStopped' => tex(mission.fetch('stopped').to_s),
    'ReportMatchCounts' => "#{score.fetch('matched_count')}/#{score.fetch('truth_count')} matched; #{score['misses'].size} misses; #{score['extra_confirmed_tracks'].size} extra tracks; #{score['invalid_estimates'].size} invalid estimates",
    'ReportThreshold' => number(detector.fetch('confidence_threshold'), 2),
    'ReportThreads' => tex(detector.fetch('cpu_threads')), 'ReportInferenceSize' => tex(detector.fetch('inference_size')),
    'ReportRateCap' => number(detector.fetch('max_rate_hz'), 1),
    'ReportProcessedCount' => processed.fetch('count').to_s, 'ReportRate' => tex(rate),
    'ReportLatency' => tex(latency), 'ReportProbeWall' => number(environment.fetch('wall_duration_sec'), 2),
    'ReportFx' => number(k[0], 6), 'ReportFy' => number(k[4], 6),
    'ReportCx' => number(k[2], 1), 'ReportCy' => number(k[5], 1),
    'ReportRgbMetadata' => "#{rgb.fetch('width')}$\\times$#{rgb.fetch('height')}, \\texttt{#{tex(rgb.fetch('encoding'))}}",
    'ReportDepthMetadata' => "#{depth.fetch('width')}$\\times$#{depth.fetch('height')}, \\texttt{#{tex(depth.fetch('encoding'))}}",
    'ReportOpticalFrame' => tex(rgb.fetch('frame')), 'ReportAmclTopic' => tex(topic),
    'ReportAmclQos' => tex("#{endpoint.fetch('qos_reliability_name')} / #{endpoint.fetch('qos_durability_name')}"),
    'ReportWaypointCount' => coverage.fetch('waypoints').to_s,
    'ReportMinimumRange' => number(coverage.fetch('minimum_range_m'), 1),
    'ReportMaximumRange' => number(coverage.fetch('maximum_range_m'), 1),
    'ReportMinimumOpticalDepth' => number(coverage.fetch('minimum_optical_depth_m', 2.611), 3),
    'ReportCoverageSpacing' => number(coverage.fetch('sample_spacing_m'), 3),
    'ReportCoverage' => coverage_text,
    'ReportCoverageStatus' => coverage['full_coverage'] == true ? 'Declared geometry coverage resolved; recognition still requires runtime validation.' : '\\textbf{Full warehouse coverage remains partial/unproven.}',
    'ReportEvidenceFiles' => inputs.map { |path| "\\texttt{#{tex(File.basename(path))}}" }.join(', ')
  }
  FileUtils.mkdir_p(output_dir)
  File.write(File.join(output_dir, 'report-data.tex'), macros.map { |key, value| macro(key, value) }.join)
  provenance = { 'schema_version' => 1, 'synthetic_layout_fixture' => !!synthetic,
                 'source_identity' => identity, 'source_commit' => current_commit,
                 'scenario_id' => score['scenario_id'],
                 'mission_status' => mission['status'], 'default_scoring_pass' => gate_pass,
                 'visually_inspected' => false, 'generated_at_utc' => Time.now.utc.iso8601,
                 'inputs' => inputs.map { |path| { 'path' => path, 'sha256' => Digest::SHA256.file(path).hexdigest } } }
  %w[docs/report.tex docs/assets/coverage-plan.png].each do |relative|
    path = File.join(ROOT, relative)
    provenance['inputs'] << { 'path' => path, 'sha256' => Digest::SHA256.file(path).hexdigest }
  end
  File.write(File.join(output_dir, 'report-provenance.json'), JSON.pretty_generate(provenance) + "\n")
  puts "Report data written from #{mission['status']}/full and #{score['matched_count']}/#{score['truth_count']} scored matches."
rescue StandardError => error
  warn "Report generation refused: #{error.message}"
  exit 2
end
