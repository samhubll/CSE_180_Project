#!/usr/bin/env ruby
# Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
require 'json'
require 'rexml/document'
require_relative '../../scripts/newcalibrated-description'

raise 'Usage: test_calibrated_description.rb STOCK CALIBRATED SPEC RESULTS' unless ARGV.size == 4
stock, calibrated = ARGV.take(2).map { |path| File.read(path) }
spec = JSON.parse(File.read(ARGV[2]))
checks = []
check = lambda do |name, &block|
  begin
    raise 'Expected condition failed' unless block.call
    checks << [name, nil]
  rescue StandardError => e
    checks << [name, e.message]
  end
end
reject = lambda do |before, after|
  begin
    CalibratedDescription.verify(before, after, spec)
    false
  rescue StandardError
    true
  end
end
mutate = lambda do |xml, path, attr, value|
  doc = REXML::Document.new(xml)
  item = REXML::XPath.first(doc, path)
  raise "Missing test element #{path}" unless item
  attr ? item.attributes[attr] = value : item.text = value
  doc.to_s
end
check.call('exact_single_plugin_change') { CalibratedDescription.verify(stock, calibrated, spec) }
check.call('generated_candidate_matches') { CalibratedDescription.semantic_hash(CalibratedDescription.generate(stock, spec)) == CalibratedDescription.semantic_hash(calibrated) }
check.call('comments_and_serialization_are_not_geometry') { CalibratedDescription.verify(stock, "<!-- test -->\n" + calibrated, spec) }
check.call('unchanged_track_is_not_calibrated') { reject.call(stock, stock) }
check.call('wrong_effective_track_rejected') { reject.call(stock, mutate.call(calibrated, '//plugin/wheel_separation', nil, '0.25')) }
check.call('plugin_wheel_radius_change_rejected') { reject.call(stock, mutate.call(calibrated, '//plugin/wheel_radius', nil, '0.04')) }
check.call('physical_left_joint_track_change_rejected') { reject.call(stock, mutate.call(calibrated, "//joint[@name='left_wheel_joint']/origin", 'xyz', '0 0.13 0.04')) }
check.call('physical_right_joint_track_change_rejected') { reject.call(stock, mutate.call(calibrated, "//joint[@name='right_wheel_joint']/origin", 'xyz', '0 -0.13 0.04')) }
check.call('camera_mount_change_rejected') { reject.call(stock, mutate.call(calibrated, "//joint[@name='oakd_rgb_camera_joint']/origin", 'xyz', '0 0 1')) }
check.call('physical_collision_radius_change_rejected') { reject.call(stock, mutate.call(calibrated, '//collision/geometry/cylinder', 'radius', '0.04')) }
check.call('friction_change_rejected') { reject.call(stock, mutate.call(calibrated, '//mu1', nil, '0.8')) }
check.call('modified_stock_and_candidate_geometry_rejected') do
  before = mutate.call(stock, '//collision/geometry/cylinder', 'radius', '0.04')
  after = mutate.call(calibrated, '//collision/geometry/cylinder', 'radius', '0.04')
  reject.call(before, after)
end
check.call('missing_diffdrive_field_rejected') do
  doc = REXML::Document.new(calibrated)
  item = REXML::XPath.first(doc, '//plugin/wheel_separation')
  item.parent.delete_element(item)
  reject.call(stock, doc.to_s)
end
check.call('duplicate_diffdrive_plugin_rejected') do
  doc = REXML::Document.new(calibrated)
  item = CalibratedDescription.plugin(doc)
  item.parent.add_element(item.deep_clone)
  reject.call(stock, doc.to_s)
end
check.call('plugin_identity_change_rejected') { reject.call(stock, mutate.call(calibrated, "//plugin[@name='gz::sim::systems::DiffDrive']", 'filename', 'other')) }
check.call('unbounded_calibration_spec_rejected') do
  begin
    CalibratedDescription.generate(stock, spec.merge('effective_separation_m' => 1.0))
    false
  rescue StandardError
    true
  end
end
suite = REXML::Element.new('testsuite')
suite.add_attributes('name' => 'calibrated_description', 'tests' => checks.size.to_s,
                     'failures' => checks.count { |_, error| error }.to_s, 'errors' => '0')
checks.each do |name, error|
  item = suite.add_element('testcase', 'name' => name)
  item.add_element('failure', 'message' => error) if error
end
FileUtils.mkdir_p(File.dirname(ARGV[3]))
File.write(ARGV[3], suite.to_s + "\n")
puts JSON.pretty_generate('checks' => checks.map(&:first), 'passed' => checks.count { |_, error| !error },
                          'failures' => checks.select { |_, error| error })
exit(checks.any? { |_, error| error } ? 1 : 0)
