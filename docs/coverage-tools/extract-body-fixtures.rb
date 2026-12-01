#!/usr/bin/env ruby
# Read source collision dimensions only; no person poses or live simulation.
require 'digest'
require 'fileutils'
require 'json'
require 'rexml/document'
require 'uri'
abort 'usage: extract-body-fixtures.rb NEW.json [MALE.sdf FEMALE.sdf]' unless [1, 3].include?(ARGV.size)
output = File.expand_path(ARGV[0])
abort "Refusing existing fixture: #{output}" if File.exist?(output)
paths = ARGV.size == 3 ? ARGV.drop(1) : [
  '/root/.gz/fuel/fuel.gazebosim.org/openrobotics/models/malevisitoronphone/2/model.sdf',
  '/root/.gz/fuel/fuel.gazebosim.org/plateau/models/casual female/1/model.sdf'
]
numbers = lambda do |text, length, default|
  values = text.nil? ? default : text.split.map { |value| Float(value) }
  raise 'Unexpected geometry vector' unless values.size == length && values.all?(&:finite?)
  values
end
bodies = paths.map do |path|
  path = File.realpath(path)
  xml = REXML::Document.new(File.read(path))
  models = REXML::XPath.match(xml, '/sdf/model')
  raise 'Expected one static source body' unless models.size == 1 && models.first.elements['static']&.text == 'true'
  model = models.first
  collisions = REXML::XPath.match(model, 'link/collision')
  raise 'Expected one source collision' unless collisions.size == 1
  collision = collisions.first
  link = collision.parent
  poses = [model, link, collision].map { |entry| numbers.call(entry.elements['pose']&.text, 6, [0, 0, 0, 0, 0, 0]) }
  body = {'name' => model.attributes['name'].gsub(/[^A-Za-z0-9_]/, '_'), 'poses' => poses,
    'model_sdf' => path, 'model_sdf_sha256' => Digest::SHA256.file(path).hexdigest}
  geometry = collision.elements['geometry']
  if geometry.elements['box']
    body['type'] = 'box'
    body['size'] = numbers.call(geometry.elements['box/size']&.text, 3, [])
    raise 'Invalid source box' unless body['size'].all?(&:positive?)
  elsif geometry.elements['mesh']
    body['type'] = 'mesh'
    uri = geometry.elements['mesh/uri'].text.strip
    body['uri'] = uri
    body['scale'] = numbers.call(geometry.elements['mesh/scale']&.text, 3, [1, 1, 1])
    raise 'Mesh must use its actual unscaled source origin' unless poses.flatten.all?(&:zero?) && body['scale'] == [1, 1, 1]
    relative = uri.include?('/files/') ? uri.split('/files/', 2).last : uri
    mesh_path = File.realpath(File.join(File.dirname(path), relative))
    raise 'Mesh escaped source model directory' unless mesh_path.start_with?(File.dirname(path) + '/')
    body['path'] = mesh_path
    body['mesh_sha256'] = Digest::SHA256.file(mesh_path).hexdigest
  else
    raise 'Unsupported body collision geometry'
  end
  body
end
FileUtils.mkdir_p(File.dirname(output))
File.write(output, JSON.pretty_generate({'scope' => 'Validation body geometry only; no person positions', 'bodies' => bodies}) + "\n")
puts "Wrote #{bodies.size} source collision bodies: #{output}"
