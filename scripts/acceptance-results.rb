#!/usr/bin/env ruby
# Offline evidence bookkeeping; no ROS subscriptions or robot control.
require 'digest'
require 'fileutils'
require 'json'
require 'open3'
require 'optparse'
require 'rexml/document'
require 'time'

ROOT = File.expand_path('..', __dir__)
STATUSES = %w[PASS FAIL BLOCKED MANUAL/PENDING].freeze

def source_identity
  patterns = %w[search/**/* detector/**/* scripts/**/* requirements-detector.txt]
  files = patterns.flat_map { |pattern| Dir.glob(File.join(ROOT, pattern)) }
                  .select { |path| File.file?(path) }
                  .reject { |path| path.match?(%r{/(?:__pycache__|\.pytest_cache|\.git)/|\.py[co]$}) }
                  .sort
  digest = Digest::SHA256.new
  files.each do |path|
    digest << path.delete_prefix(ROOT + '/') << "\0" << File.binread(path) << "\0"
  end
  digest.hexdigest
end

def artifact(path)
  absolute = File.expand_path(path, ROOT)
  raise "Missing evidence artifact: #{absolute}" unless File.file?(absolute)
  { 'path' => absolute, 'sha256' => Digest::SHA256.file(absolute).hexdigest,
    'bytes' => File.size(absolute) }
end

def current_commit
  text, status = Open3.capture2('git', '-C', ROOT, 'rev-parse', 'HEAD')
  status.success? ? text.strip : 'unavailable'
end

def read_json(path)
  JSON.parse(File.read(path))
end

def write_json(path, object)
  FileUtils.mkdir_p(File.dirname(path))
  if object.is_a?(Hash) && object['gate_id'] && File.file?(path)
    prior = read_json(path)
    if prior['gate_id']
      history = File.join(File.dirname(path), 'history')
      FileUtils.mkdir_p(history)
      suffix = Time.now.utc.strftime('%Y%m%dT%H%M%S.%NZ')
      FileUtils.cp(path, File.join(history, "#{prior['gate_id']}-#{suffix}.json"))
    end
  end
  File.write(path, JSON.pretty_generate(object) + "\n")
end

def record(gate, status, scenario, summary, artifacts, metrics = {})
  { 'schema_version' => 1, 'gate_id' => gate, 'status' => status,
    'source_identity' => source_identity, 'source_commit' => current_commit,
    'scenario_id' => scenario, 'observed_at_utc' => Time.now.utc.iso8601(6),
    'summary' => summary, 'evidence' => artifacts.map { |path| artifact(path) },
    'metrics' => metrics }
end

def xml_test_summary(paths)
  totals = { 'tests' => 0, 'failures' => 0, 'errors' => 0, 'skipped' => 0 }
  paths.each do |path|
    root = REXML::Document.new(File.read(path)).root
    raise "Malformed test XML #{path}" unless %w[testsuite testsuites].include?(root&.name)
    # Count test cases directly: nested <testsuites> aggregate attributes can
    # otherwise cause double counting or omit ROS lint results.
    REXML::XPath.each(root, './/testcase') do |testcase|
      totals['tests'] += 1
      totals['failures'] += 1 if testcase.elements['failure']
      totals['errors'] += 1 if testcase.elements['error']
      totals['skipped'] += 1 if testcase.elements['skipped']
    end
  end
  totals
end

def boolean_metrics(metrics, names)
  missing = names.reject { |name| metrics[name] == true }
  missing.empty? ? nil : 'Unverified required metrics: ' + missing.join(', ')
end

def numeric_metric(metrics, name, minimum: nil, maximum: nil)
  value = metrics[name]
  return "Missing finite metric #{name}" unless value.is_a?(Numeric) && value.finite?
  return "Metric #{name} below #{minimum}" if minimum && value < minimum
  return "Metric #{name} above #{maximum}" if maximum && value > maximum
  nil
end

def json_artifact(row, key)
  path = row.fetch('metrics', {})[key]
  raise "Missing #{key} artifact reference" unless path.is_a?(String)
  expanded = File.expand_path(path, ROOT)
  listed = row.fetch('evidence', []).any? { |entry| File.expand_path(entry['path'], ROOT) == expanded }
  raise "#{key} must be included in hashed evidence" unless listed
  read_json(expanded)
end

def mission_error(mission, expected_identity)
  return 'Mission artifact has stale/missing source identity' unless mission['source_identity'] == expected_identity
  return 'Mission result is not completed/full/stopped' unless mission['status'] == 'completed' &&
      mission['mode'] == 'full' && mission['stopped'] == true
  required = mission['views_required']
  return 'Required views are missing or not all complete' unless required.is_a?(Integer) &&
      required.positive? && mission['views_completed'] == required && mission['missed_views'] == []
  returned = mission.fetch('return', {})
  return 'Home action did not succeed' unless %w[success SUCCEEDED].include?(returned['action_result'])
  numeric_metric(returned, 'xy_error', minimum: 0, maximum: 0.25) ||
    numeric_metric(returned, 'yaw_error', minimum: 0, maximum: 0.10)
end

def validate_metrics(row, requirement)
  metrics = row.fetch('metrics', {})
  case requirement['id']
  when 'A4'
    boolean_metrics(metrics, %w[map_verified amcl_verified clock_progression camera_contract
                              tf_chain simulated_time])
  when 'B2'
    boolean_metrics(metrics, %w[stable_ids marker_reset marker_reconnect
                              distinct_confirmation merge_boundary])
  when 'B3'
    boolean_metrics(metrics, %w[perception_during_motion image_time_tf preserved_headers
                              bounded_history no_fake_points]) ||
      numeric_metric(metrics, 'processed_images', minimum: 2) ||
      numeric_metric(metrics, 'processing_rate_sim_hz', minimum: 0.001) ||
      numeric_metric(metrics, 'max_latency_sim_sec', minimum: 0, maximum: 5.0)
  when 'D2', 'D4', 'E4'
    error = mission_error(json_artifact(row, 'mission_path'), row['source_identity'])
    error ||= numeric_metric(metrics, 'second_start_separation_m', minimum: 1.0) if requirement['id'] == 'E4'
    error
  when 'D3', 'E1', 'E2', 'E3'
    score = json_artifact(row, 'score_path')
    return 'Independent one-to-one scoring did not pass' unless score['pass'] == true &&
        score['person_scoring_pass'] == true && score['mission_completion_pass'] == true &&
        score['scenario_id'] == requirement['scenario_id'] &&
        score['horizontal_tolerance_m'].is_a?(Numeric) && score['horizontal_tolerance_m'] <= 0.5 &&
        score['minimum_distinct_images'].is_a?(Integer) && score['minimum_distinct_images'] >= 2
    return 'Scored result has stale source identity' unless score['source_identity'] == row['source_identity']
    if requirement['id'].start_with?('E')
      return boolean_metrics(metrics, %w[visibility_verified placement_verified full_search])
    end
    nil
  when 'D5'
    mission = json_artifact(row, 'mission_path')
    return 'Mission artifact has stale/missing source identity' unless mission['source_identity'] == row['source_identity']
    numeric_metric(mission, 'sim_duration', minimum: 0.001) ||
      numeric_metric(mission, 'wall_duration', minimum: 0.001) ||
      (mission['people'].is_a?(Array) ? nil : 'No final people list')
  when 'E5'
    boolean_metrics(metrics, %w[obstacle_verified bounded_response removed recovery_success])
  when 'E6'
    boolean_metrics(metrics, %w[diagnostic_observed one_to_one_scored limitation_reported])
  when 'E7'
    boolean_metrics(metrics, %w[complete_geometry_analysis execution_tolerances_considered
                              residuals_individually_explained]) ||
      numeric_metric(metrics, 'unexplained_safe_gap_area_m2', minimum: 0, maximum: 0) ||
      numeric_metric(metrics, 'unexplained_open_gap_area_m2', minimum: 0, maximum: 0)
  when /^F[1-7]$/
    boolean_metrics(metrics, %w[loss_or_failure_actually_injected bounded_response
                              no_false_success stopped cleanup_verified])
  when 'G1'
    boolean_metrics(metrics, %w[all_required_sections full_mission_table annotated_map]) ||
      numeric_metric(metrics, 'pdf_pages', minimum: 1, maximum: 2)
  when 'G2'
    boolean_metrics(metrics, %w[pages_rendered visually_inspected readable no_clipping])
  when 'G3'
    package = json_artifact(row, 'packaging_path')
    return 'Packaging artifact has stale/missing source identity' unless package['source_identity'] == row['source_identity']
    boolean_metrics(package, %w[whole_workspace integrity_verified expected_paths_verified
                              separate_extraction source_build_passed exclusions_documented])
  when 'G4'
    boolean_metrics(metrics, %w[rviz_map rviz_localization rviz_confirmed_markers gazebo_motion])
  else
    nil
  end
end

def render_results(evidence_dir, output_dir, mode)
  definition = read_json(File.join(ROOT, 'docs/acceptance-requirements.json'))
  scenarios = read_json(File.join(ROOT, 'docs/scenarios.json'))['scenarios'].map { |s| s['id'] }
  identity = source_identity
  requirements = definition.fetch('requirements')
  records = Dir.glob(File.join(evidence_dir, '**/*.json')).sort.filter_map do |path|
    begin
      row = read_json(path)
      next unless row.is_a?(Hash) && row['gate_id']
      row.merge('_record_path' => path)
    rescue JSON::ParserError
      nil
    end
  end
  rows = requirements.map do |requirement|
    candidates = records.select { |row| row['gate_id'] == requirement['id'] }
    # A later run can supersede an old record; preserve all record paths for audit.
    row = candidates.max_by do |entry|
      [entry['observed_at_utc'].to_s, entry['_record_path'].include?('/history/') ? 0 : 1,
       File.mtime(entry['_record_path']).to_f, entry['_record_path']]
    end
    result = requirement.merge('status' => 'MANUAL/PENDING', 'summary' => 'Required evidence not recorded',
                               'evidence' => [], 'record_paths' => candidates.map { |r| r['_record_path'] })
    next result unless row
    errors = []
    errors << 'Invalid result status' unless STATUSES.include?(row['status'])
    errors << 'Stale source/configuration identity' unless row['source_identity'] == identity
    errors << 'Wrong/unknown scenario ID' unless row['scenario_id'] == requirement['scenario_id'] &&
        scenarios.include?(row['scenario_id'])
    begin
      Time.iso8601(row.fetch('observed_at_utc'))
    rescue ArgumentError, KeyError
      errors << 'Missing valid observed UTC timestamp'
    end
    artifacts = row.fetch('evidence', [])
    errors << 'PASS requires hashed evidence artifacts' if row['status'] == 'PASS' && artifacts.empty?
    artifacts.each do |entry|
      path = File.expand_path(entry.fetch('path', ''), ROOT)
      if !File.file?(path)
        errors << "Missing artifact #{path}"
      elsif entry['sha256'] != Digest::SHA256.file(path).hexdigest
        errors << "Artifact changed: #{path}"
      end
    end
    if row['status'] == 'PASS' && errors.empty?
      begin
        reason = validate_metrics(row, requirement)
        errors << reason if reason
      rescue StandardError => error
        errors << error.message
      end
    end
    result['status'] = errors.empty? ? row['status'] : 'FAIL'
    result['summary'] = errors.empty? ? row.fetch('summary', '') : errors.join('; ')
    result['evidence'] = artifacts
    result['metrics'] = row.fetch('metrics', {})
    result['observed_at_utc'] = row['observed_at_utc']
    result
  end
  failed = rows.select { |row| row['required'] && row['status'] != 'PASS' }
  automated = rows.select { |row| row['required'] && row['kind'] == 'automated' }
  automatic_pass = automated.all? { |row| row['status'] == 'PASS' }
  overall = failed.empty? ? 'PASS' : 'INCOMPLETE'
  exit_ok = mode == 'full' ? failed.empty? : automatic_pass
  matrix = { 'schema_version' => 1, 'mode' => mode, 'generated_at_utc' => Time.now.utc.iso8601,
             'source_commit' => current_commit, 'source_identity' => identity,
             'requirements_sha256' => Digest::SHA256.file(File.join(ROOT, 'docs/acceptance-requirements.json')).hexdigest,
             'scenarios_sha256' => Digest::SHA256.file(File.join(ROOT, 'docs/scenarios.json')).hexdigest,
             'automated_result' => automatic_pass ? 'PASS' : 'INCOMPLETE',
             'overall_result' => overall, 'exit_code' => exit_ok ? 0 : 1,
             'required_not_passed' => failed.map { |row| row['id'] }, 'requirements' => rows,
             'manual_preparation' => definition.fetch('manual_preparation') }
  FileUtils.mkdir_p(output_dir)
  write_json(File.join(output_dir, 'acceptance.json'), matrix)
  lines = ["# Final acceptance: #{overall}", '', "Mode: `#{mode}`. Source commit: `#{current_commit}`.",
           "Source/configuration SHA256: `#{identity}`.", '',
           "Automated gates: #{matrix['automated_result']}; overall required gates: #{overall}.",
           "#{failed.size}/#{rows.size} required gates have not passed. Exit: #{matrix['exit_code']}.", '',
           '| Requirement | Scenario | Status | Evidence and result |', '| --- | --- | --- | --- |']
  rows.each do |row|
    evidence = row['evidence'].map { |entry| "[#{File.basename(entry['path'])}](#{entry['path']})" }.join(', ')
    text = row['summary'].to_s.gsub('|', '\\|').gsub("\n", ' ')
    lines << "| #{row['id']} #{row['title']} | #{row['scenario_id']} | **#{row['status']}** | #{text} #{evidence} |"
  end
  lines += ['', 'Student oral explanation remains a separate **MANUAL/PENDING** preparation checklist.',
            'Numeric checks and these records do not automatically certify an oral demonstration.']
  File.write(File.join(output_dir, 'acceptance.md'), lines.join("\n") + "\n")
  puts "Automated: #{matrix['automated_result']} / OVERALL #{overall}; #{failed.size} required gates not passed."
  puts File.join(output_dir, 'acceptance.json')
  matrix['exit_code']
end

if $PROGRAM_NAME == __FILE__
  options = { artifacts: [], metrics: {}, mode: 'full' }
  parser = OptionParser.new do |opts|
    opts.on('--identity') { options[:identity] = true }
    opts.on('--record') { options[:record] = true }
    opts.on('--gate ID') { |value| options[:gate] = value }
    opts.on('--status STATUS') { |value| options[:status] = value }
    opts.on('--scenario ID') { |value| options[:scenario] = value }
    opts.on('--summary TEXT') { |value| options[:summary] = value }
    opts.on('--artifact PATH') { |value| options[:artifacts] << value }
    opts.on('--metrics PATH') { |value| options[:metrics] = read_json(value) }
    opts.on('--output PATH') { |value| options[:output] = value }
    opts.on('--evidence-dir PATH') { |value| options[:evidence_dir] = value }
    opts.on('--output-dir PATH') { |value| options[:output_dir] = value }
    opts.on('--mode MODE', %w[full automated]) { |value| options[:mode] = value }
  end
  begin
    parser.parse!
    if options[:identity]
      puts source_identity
    elsif options[:record]
      raise 'Record requires gate/status/scenario/summary/output' unless
        %i[gate status scenario summary output].all? { |key| options[key] }
      raise 'Unknown status' unless STATUSES.include?(options[:status])
      write_json(options[:output], record(options[:gate], options[:status], options[:scenario],
                 options[:summary], options[:artifacts], options[:metrics]))
    else
      raise 'Render requires --evidence-dir and --output-dir' unless options[:evidence_dir] && options[:output_dir]
      exit render_results(options[:evidence_dir], options[:output_dir], options[:mode])
    end
  rescue StandardError => error
    warn "Acceptance bookkeeping failed: #{error.message}"
    exit 2
  end
end
