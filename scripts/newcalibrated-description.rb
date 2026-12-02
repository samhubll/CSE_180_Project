#!/usr/bin/env ruby
# Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
# Build-time description generation only. No ROS node, motion or truth input.
require 'digest'
require 'fileutils'
require 'json'
require 'open3'
require 'optparse'
require 'rexml/document'

module CalibratedDescription
  module_function

  def tree(element)
    [element.expanded_name,
     element.attributes.map { |name, value| [name, value] }.sort,
     element.texts.map(&:value).join.split.join(' '),
     element.elements.map { |child| tree(child) }]
  end

  def semantic_hash(xml)
    Digest::SHA256.hexdigest(JSON.generate(tree(REXML::Document.new(xml).root)))
  end

  def plugin(document)
    matches = REXML::XPath.match(document, '//plugin').select do |p|
      p.attributes['name'] == 'gz::sim::systems::DiffDrive' ||
        p.attributes['filename'] == 'gz-sim-diff-drive-system'
    end
    raise 'Require exactly one original DiffDrive plugin' unless matches.size == 1
    item = matches.first
    unless item.attributes['name'] == 'gz::sim::systems::DiffDrive' &&
           item.attributes['filename'] == 'gz-sim-diff-drive-system'
      raise 'Unexpected DiffDrive identity'
    end
    %w[wheel_separation wheel_radius left_joint right_joint].each do |name|
      raise "Require exactly one #{name}" unless item.get_elements(name).size == 1
    end
    item
  end

  def verify(stock_xml, calibrated_xml, spec)
    raise 'Unreviewed expanded upstream robot semantics' unless
      semantic_hash(stock_xml) == spec.fetch('stock_semantic_sha256')
    stock = REXML::Document.new(stock_xml)
    changed = REXML::Document.new(calibrated_xml)
    original = plugin(stock)
    candidate = plugin(changed)
    nominal = spec.fetch('nominal_separation_m')
    effective = spec.fetch('effective_separation_m')
    raise 'Invalid effective track' unless effective.finite? && effective > nominal && effective < nominal * 1.10
    raise 'Unexpected original wheel separation' unless Float(original.elements['wheel_separation'].text) == nominal
    raise 'Wrong calibrated wheel separation' unless Float(candidate.elements['wheel_separation'].text) == effective
    raise 'Unexpected original wheel radius' unless Float(original.elements['wheel_radius'].text) == spec.fetch('wheel_radius_m')
    candidate.elements['wheel_separation'].text = original.elements['wheel_separation'].text
    raise 'Changes beyond the single effective separation field' unless tree(stock.root) == tree(changed.root)
    true
  end

  def generate(stock_xml, spec)
    document = REXML::Document.new(stock_xml)
    item = plugin(document)
    raise 'Unexpected original wheel separation' unless Float(item.elements['wheel_separation'].text) == spec.fetch('nominal_separation_m')
    item.elements['wheel_separation'].text = format('%.9f', spec.fetch('effective_separation_m'))
    result = ''
    REXML::Formatters::Default.new.write(document, result)
    result << "\n"
    verify(stock_xml, result, spec)
    result
  end

  def file_record(path)
    { 'path' => File.expand_path(path), 'bytes' => File.size(path),
      'sha256' => Digest::SHA256.file(path).hexdigest }
  end
end

if $PROGRAM_NAME == __FILE__
  options = {}
  OptionParser.new do |p|
    %w[upstream-share spec output stock-output manifest xacro].each do |name|
      p.on("--#{name} VALUE") { |value| options[name] = value }
    end
  end.parse!
  begin
    %w[upstream-share spec output stock-output manifest xacro].each { |key| options.fetch(key) }
    spec = JSON.parse(File.read(options['spec']))
    share = File.realpath(options['upstream-share'])
    actual_paths = Dir.glob(File.join(share, 'urdf', '**', '*.xacro')).map { |p| p.delete_prefix(share + '/') }.sort
    pins = spec.fetch('upstream_xacro_sha256')
    raise 'Upstream description file set changed' unless actual_paths == pins.keys.sort
    pins.each do |relative, sha|
      raise "Upstream source changed: #{relative}" unless Digest::SHA256.file(File.join(share, relative)).hexdigest == sha
    end
    input = File.join(share, spec.fetch('top_level_xacro'))
    stock, errors, status = Open3.capture3(options['xacro'], input)
    raise "Stock xacro expansion failed: #{errors}" unless status.success?
    calibrated = CalibratedDescription.generate(stock, spec)
    %w[output stock-output manifest].each { |key| FileUtils.mkdir_p(File.dirname(File.expand_path(options[key]))) }
    File.write(options['stock-output'], stock)
    File.write(options['output'], calibrated)
    record = {
      'scope' => 'Generated stock robot with ONLY effective DiffDrive wheel_separation replaced; no physical geometry or truth input',
      'nominal_separation_m' => spec.fetch('nominal_separation_m'),
      'effective_separation_m' => spec.fetch('effective_separation_m'),
      'calibration_method' => spec.fetch('calibration_method'),
      'stock_semantic_sha256' => CalibratedDescription.semantic_hash(stock),
      'single_field_semantic_diff_verified' => true,
      'physical_joint_geometry_wheel_radius_and_sensors_unchanged' => true,
      'runtime_calibration_validated' => false,
      'upstream_xacro_sha256' => pins,
      'artifacts' => %w[spec xacro stock-output output].map { |key| CalibratedDescription.file_record(options[key]) }
    }
    File.write(options['manifest'], JSON.pretty_generate(record) + "\n")
    puts "Generated calibrated description; exactly one semantic field changed to #{spec.fetch('effective_separation_m')}m"
  rescue StandardError => e
    warn e.message
    exit 1
  end
end
