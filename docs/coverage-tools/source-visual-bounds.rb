#!/usr/bin/env ruby
# Asset-specific offline bounds, not a Gazebo renderer/recognition certificate.
require 'rexml/document'
require 'json'
require 'digest'
abort 'source-visual-bounds.rb MALE_VISUAL.obj FEMALE_VISUAL.dae OUTPUT.json' unless ARGV.size == 3
male_path, female_path, output = ARGV
abort 'Unexpected assets' unless File.basename(male_path) == 'MaleVisitorStatic.obj' &&
                                 File.basename(female_path) == 'casual_female.dae'
male = File.readlines(male_path).select { |line| line.start_with?('v ') }
           .map { |line| line.split.drop(1).map { |v| Float(v) } }
doc = REXML::Document.new(File.read(female_path))
ns = { 'c' => doc.root.namespace }
unit = REXML::XPath.first(doc, '//c:asset/c:unit', ns)
up = REXML::XPath.first(doc, '//c:asset/c:up_axis', ns)
abort 'Unsupported units/up-axis' unless Float(unit.attributes['meter']) == 1 && up.text.strip == 'Z_UP'
geometries = {}
REXML::XPath.each(doc, '//c:geometry', ns) { |g| geometries[g.attributes['id']] = g }
female = []
REXML::XPath.each(doc, '//c:visual_scene/c:node', ns) do |node|
  instance = REXML::XPath.first(node, 'c:instance_geometry', ns)
  next unless instance
  geometry = geometries.fetch(instance.attributes['url'].delete_prefix('#'))
  input = REXML::XPath.match(geometry, 'c:mesh/c:vertices/c:input', ns)
                     .find { |i| i.attributes['semantic'] == 'POSITION' }
  id = input.attributes['source'].delete_prefix('#')
  source = REXML::XPath.match(geometry, 'c:mesh/c:source', ns)
                      .find { |s| s.attributes['id'] == id }
  points = REXML::XPath.first(source, 'c:float_array', ns).text.split.map { |v| Float(v) }
  matrix = REXML::XPath.first(node, 'c:matrix', ns).text.split.map { |v| Float(v) }
  abort 'Unsupported matrix' unless matrix.size == 16
  points.each_slice(3) do |p|
    x, y, z = 3.times.map { |i| matrix[i * 4 + 3] + 3.times.sum { |j| matrix[i * 4 + j] * p[j] } }
    # This cached source SDF's visual pose: xyz=(0,0,.02), roll=.04.
    female << [x, y * Math.cos(0.04) - z * Math.sin(0.04),
               y * Math.sin(0.04) + z * Math.cos(0.04) + 0.02]
  end
end
bounds = lambda do |points|
  abort 'Empty/nonfinite geometry' if points.empty? || points.flatten.any? { |v| !v.finite? }
  { vertices: points.size, bounds_xyz_m: 3.times.map { |i| points.map { |p| p[i] }.minmax },
    maximum_root_xy_radius_m: points.map { |p| Math.hypot(p[0], p[1]) }.max }
end
result = {
  scope: 'Declared cached-source visual geometry interpretation only; no person positions',
  male: bounds.call(male), female: bounds.call(female),
  female_interpretation: 'COLLADA node matrices, meter=1, Z_UP kept, then SDF roll=.04 and z=.02',
  source_sha256: [male_path, female_path].to_h { |path| [path, Digest::SHA256.file(path).hexdigest] },
  declared_bounding_cylinder_radius_m: 0.46,
  renderer_loading_equivalence_verified: false,
  static_visual_occluder_enclosure_verified: false,
  central_roi_depth_support_verified: false, recognition_verified: false
}
abort 'Declared cylinder does not enclose both source visuals' unless
  [result[:male], result[:female]].all? { |body| body[:maximum_root_xy_radius_m] < 0.46 }
File.write(output, JSON.pretty_generate(result) + "\n")
puts JSON.pretty_generate(result)
