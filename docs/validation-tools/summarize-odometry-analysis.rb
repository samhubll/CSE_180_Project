#!/usr/bin/env ruby
# Publish compact measured diagnostics; raw captures remain outside Git.
require 'json'
require 'digest'
require 'fileutils'
abort 'summarize-odometry-analysis.rb ANALYSIS.json SELF_TEST.json OUTPUT.json' unless ARGV.size == 3
analysis_path, self_test_path, output = ARGV
analysis = JSON.parse(File.read(analysis_path))
summary = analysis.reject { |key, _| key == 'action_windows' }
summary['action_window_summary'] = analysis.fetch('action_windows', []).map do |window|
  window.slice('action', 'start_sim_ns', 'end_sim_ns', 'terminal_event', 'closed_window')
end
summary['self_test'] = JSON.parse(File.read(self_test_path))
summary['initial_self_test_fixture_failure'] = {
  occurred: true,
  reason: 'Path test used an absolute final yaw instead of adding its declared 0.5rad turn',
  correction: 'Corrected only the synthetic final yaw; reran all tests before retaining results'
}
summary['analysis_file'] = { path: analysis_path, sha256: Digest::SHA256.file(analysis_path).hexdigest }
summary['input_files'] = analysis.fetch('input_files').map do |input|
  input.merge('sha256' => Digest::SHA256.file(input.fetch('path')).hexdigest)
end
source = 'docs/validation-tools/odometry_analysis.cpp'
source_sha = Digest::SHA256.file(source).hexdigest
abort 'Analysis binary source identity does not match retained source' unless
  analysis.fetch('analysis_source_sha256') == source_sha
summary['analyzer_source_file'] = { path: source, sha256: source_sha }
summary['raw_matched_samples'] = %w[odom amcl].to_h do |type|
  path = "#{analysis_path}.#{type}.csv"
  [type, { path: path, sha256: Digest::SHA256.file(path).hexdigest }]
end
summary['not_an_odometry_noise_model_fit'] = true
summary['supports_reducing_amcl_alpha'] = false
summary['physical_pose_domain_scope'] = 'Observed native subset only; neither all future poses nor E7 acceptance'
FileUtils.mkdir_p(File.dirname(output))
File.write(output, JSON.pretty_generate(summary) + "\n")
puts "Wrote #{output}: #{Digest::SHA256.file(output).hexdigest}"
