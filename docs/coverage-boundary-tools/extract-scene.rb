#!/usr/bin/env ruby
# Offline validation only. Resolve fixed collision models; never emit person/robot poses.
require 'digest'
require 'json'
require 'optparse'
require 'rexml/document'

options = { includes: File.join(__dir__, 'fixed-includes.json') }
OptionParser.new do |parser|
  parser.banner = 'extract-scene.rb --output SCENE.json [--includes FIXED.json | --world WORLD.sdf]'
  parser.on('--includes PATH') { |value| options[:includes] = value }
  parser.on('--world PATH') { |value| options[:world] = value }
  parser.on('--output PATH') { |value| options[:output] = value }
end.parse!
abort 'Missing --output' unless options[:output]

CACHE = '/root/.gz/fuel/fuel.gazebosim.org'.freeze
FIXED_MODELS = ['warehouse', 'shelf', 'shelf_big', 'jersey barrier', 'foldable_chair', 'table'].freeze

def text(element, path, default = '')
  (element.elements[path]&.text || default).strip
end

def pose(element)
  text(element, 'pose', '0 0 0 0 0 0').split.map(&:to_f)
end

def cached_model(uri)
  match = uri.match(%r{https://fuel.gazebosim.org/1\.0/([^/]+)/models/([^/]+)(?:/(\d+))?$})
  raise "Unsupported fixed model URI: #{uri}" unless match
  base = File.join(CACHE, match[1].downcase, 'models', match[2].downcase)
  versions = Dir.children(base).select { |version| version.match?(/^\d+$/) }.sort_by(&:to_i)
  raise "Ambiguous cached version: #{base}" unless versions.size == 1 || match[3]
  File.join(base, match[3] || versions.last, 'model.sdf')
end

sources = []
if options[:world]
  # Check the URI basename before reading any include pose. Only these known
  # fixed warehouse assets are relevant; person, robot, dynamic chair, and all
  # other inclusions are skipped. XML comments are not traversed as elements.
  sources << options[:world]
  includes = []
  document = REXML::Document.new(File.read(options[:world]))
  document.elements.each('sdf/world/include') do |element|
    uri = text(element, 'uri')
    model_name = uri.sub(%r{/\d+$}, '').split('/').last.to_s.downcase
    next unless FIXED_MODELS.include?(model_name)
    includes << {
      'name' => text(element, 'name'), 'uri' => uri,
      'model_sdf' => cached_model(uri), 'world_pose' => pose(element)
    }
  end
else
  sources << options[:includes]
  includes = JSON.parse(File.read(options[:includes])).fetch('includes')
end

scene = includes.map do |entry|
  model_path = entry.fetch('model_sdf')
  sources << model_path
  model = REXML::Document.new(File.read(model_path)).elements['sdf/model']
  raise "Expected static model: #{model_path}" unless text(model, 'static', 'false').match?(/^(true|1)$/)
  item = entry.merge('static' => true, 'model_pose' => pose(model), 'collisions' => [])
  model.elements.each('link') do |link|
    link.elements.each('collision') do |collision|
      geometry = collision.elements['geometry']
      record = {
        'name' => collision.attributes['name'], 'link_pose' => pose(link),
        'collision_pose' => pose(collision)
      }
      if (box = geometry.elements['box'])
        record.merge!('type' => 'box', 'size' => text(box, 'size').split.map(&:to_f))
      elsif (cylinder = geometry.elements['cylinder'])
        record.merge!('type' => 'cylinder', 'radius' => text(cylinder, 'radius').to_f,
                      'length' => text(cylinder, 'length').to_f)
      elsif (mesh = geometry.elements['mesh'])
        uri = text(mesh, 'uri')
        raise "Expected local fixed mesh: #{uri}" if uri.start_with?('http')
        path = File.expand_path(uri, File.dirname(model_path))
        sources << path
        record.merge!('type' => 'mesh', 'scale' => text(mesh, 'scale', '1 1 1').split.map(&:to_f),
                      'path' => path)
      else
        raise "Unsupported collision geometry in #{model_path}"
      end
      item['collisions'] << record
    end
  end
  item
end
File.write(options[:output], JSON.pretty_generate(scene) + "\n")
File.write(options[:output] + '.sha256', sources.uniq.sort.map do |path|
  "#{Digest::SHA256.file(path).hexdigest}  #{File.expand_path(path)}"
end.join("\n") + "\n")
puts "static_models=#{scene.size} collisions=#{scene.sum { |model| model['collisions'].size }}"
