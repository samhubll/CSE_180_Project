catalog_path, id, operation, dir = ARGV
catalog = JSON.parse(File.read(catalog_path))
scenarios = catalog.fetch('scenarios')
scenario = scenarios.find { |entry| entry['id'] == id } or abort "Unknown scenario #{id}"
defaults = scenarios.find { |entry| entry['id'] == 'default-world' }.fetch('truth')
source = defaults.find { |entry| entry['id'] == 'default-standing' } or abort 'No standing clone template in catalog'
base_names = defaults.map { |entry| entry.fetch('model') }
validation = scenarios.reject { |entry| entry['id'] == 'default-world' }
                      .flat_map { |entry| entry.fetch('truth', []) }
                      .reject { |entry| base_names.include?(entry.fetch('model')) }
                      .uniq { |entry| entry.fetch('model') }
native = JSON.parse(File.read(File.join(dir, 'before-pose.json'))).fetch('pose')
present = native.map { |entry| entry.fetch('name', '') }
owner_path = ENV.fetch('CSE180_FIXTURE_OWNERSHIP')
owners = File.file?(owner_path) ? JSON.parse(File.read(owner_path)) : {}
entries = if operation == '--restore-defaults'
            validation
          else
            scenario.fetch('truth', []).reject { |entry| base_names.include?(entry.fetch('model')) }
          end
abort 'This operation requires an added-person or close-pair fixture scenario' if entries.empty? && operation != '--restore-defaults'
entries.each do |entry|
  name = entry.fetch('model')
  abort 'Private helper only accepts e7_ names' unless name.match?(/\Ae7_[A-Za-z0-9_]+\z/)
  abort 'Fixture model names cannot contain control characters' if name.match?(/[\x00-\x1f\x7f]/)
  abort 'Refusing to alter a default model as an added fixture' if base_names.include?(name)
end
if operation != '--spawn'
  entries.select { |entry| present.include?(entry['model']) }.each do |entry|
    name = entry.fetch('model')
    owner = owners[name]
    actual = native.find { |pose| pose['name'] == name }
    abort "Refusing unowned catalog-name entity: #{name}" unless owner &&
      (owner['native_id'].nil? || owner['native_id'].to_s == actual.fetch('id').to_s)
  end
end
if operation == '--spawn'
  abort "Clone template is absent: #{source['model']}" unless present.include?(source['model'])
  overlaps = entries.map { |entry| entry['model'] } & present
  abort "Refusing existing fixture names: #{overlaps.join(', ')}" unless overlaps.empty?
end
quote = ->(value) { JSON.generate(value) }
pose = lambda do |entry|
  coordinates = %w[x y z yaw].map { |key| Float(entry.fetch(key)) }
  abort 'Fixture coordinates must be finite' unless coordinates.all?(&:finite?)
  x, y, z, yaw = coordinates
  "position:{x:#{x},y:#{y},z:#{z}}, orientation:{z:#{Math.sin(yaw / 2)},w:#{Math.cos(yaw / 2)}}"
end
commands = []
template = nil
# Capture current defaults as validation expectations, never mutation targets.
unchanged_defaults = defaults.map do |entry|
  actual = native.find { |row| row['name'] == entry.fetch('model') }
  abort "Original default absent: #{entry['model']}" unless actual && actual.key?('id')
  p, q = actual.fetch('position', {}), actual.fetch('orientation', {})
  xyz = %w[x y z].map { |axis| Float(p.fetch(axis, 0)) }
  x, y, z, w = %w[x y z w].map { |axis| Float(q.fetch(axis, axis == 'w' ? 1 : 0)) }
  abort 'Invalid original default pose' unless (xyz + [x,y,z,w]).all?(&:finite?) &&
    ((x*x+y*y+z*z+w*w)-1.0).abs <= 1e-6
  { 'model' => entry.fetch('model'), 'native_id' => actual.fetch('id'),
    'x' => xyz[0], 'y' => xyz[1], 'z' => xyz[2],
    'yaw' => Math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)) }
end
if operation == '--spawn'
  # Gazebo's recursive clone path checks the source's child link names when
  # renaming is false, and suffixes even the requested root name when true.
  # Build a new exact-name model from the same cached SDF instead.
  fuel_file = lambda do |uri|
    parsed = URI.parse(uri)
    raise "Expected a cached Fuel URI: #{uri}" unless %w[http https].include?(parsed.scheme)
    parts = parsed.path.split('/').reject(&:empty?).map { |value| URI.decode_www_form_component(value) }
    parts.shift if parts.first&.match?(/\A\d+\.\d+\z/)
    model_index = parts.index('models') or raise "No model path in #{uri}"
    owner = parts.fetch(model_index - 1).downcase
    model = parts.fetch(model_index + 1).downcase
    base = File.join(ENV.fetch('CSE180_FIXTURE_FUEL_CACHE', File.join(Dir.home, '.gz/fuel')),
                     parsed.host, owner, 'models', model)
    tail = parts[(model_index + 2)..] || []
    version = tail.first&.match?(/\A\d+\z/) ? tail.shift : nil
    version ||= Dir.glob(File.join(base, '*')).select { |path| File.basename(path).match?(/\A\d+\z/) }
                   .max_by { |path| File.basename(path).to_i }&.then { |path| File.basename(path) }
    raise "Fuel model is not cached: #{uri}" unless version
    tail.shift if tail.first == 'files'
    path = File.join(base, version, *(tail.empty? ? ['model.sdf'] : tail))
    raise "Fuel file is not cached: #{path}" unless File.file?(path)
    File.realpath(path)
  end
  sdf_path = ENV['CSE180_FIXTURE_TEMPLATE_SDF']
  abort 'Private E7 spawn requires explicit CSE180_FIXTURE_TEMPLATE_SDF' unless sdf_path && !sdf_path.empty?
  pinned = scenario.fetch('template')
  abort 'Wrong private source SDF path/hash' unless File.realpath(sdf_path) == pinned.fetch('model_sdf') &&
    Digest::SHA256.file(sdf_path).hexdigest == pinned.fetch('model_sdf_sha256')
  pinned.fetch('resources').each do |resource|
    path = resource.fetch('path')
    abort "Changed/missing pinned source resource: #{path}" unless File.file?(path) &&
      File.size(path) == resource.fetch('bytes') && Digest::SHA256.file(path).hexdigest == resource.fetch('sha256')
  end
  unless sdf_path
    world_sdf = ENV.fetch('CSE180_FIXTURE_WORLD_SDF',
                         '/opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds/warehouse.sdf')
    world_xml = REXML::Document.new(File.read(world_sdf))
    include_xml = REXML::XPath.match(world_xml, '//include').find do |entry|
      entry.elements['name']&.text&.strip == source.fetch('model')
    end
    raise 'Standing-model include is absent from configured world SDF' unless include_xml
    sdf_path = fuel_file.call(include_xml.elements['uri'].text.strip)
  end
  sdf_path = File.realpath(sdf_path)
  model_xml = REXML::Document.new(File.read(sdf_path))
  raise 'Template must contain one top-level model' unless REXML::XPath.match(model_xml, '/sdf/model').size == 1
  abort 'Wrong top-level source body' unless model_xml.root.elements['model'].attributes['name'] == pinned.fetch('source_top_level_model')
  resolved = []
  REXML::XPath.each(model_xml, '//uri') do |element|
    uri = element.text.to_s.strip
    local = if uri.match?(%r{\Ahttps?://})
              fuel_file.call(uri)
            elsif uri.start_with?('file://')
              File.expand_path(uri.delete_prefix('file://'), File.dirname(sdf_path))
            elsif !uri.match?(%r{\A[a-zA-Z][a-zA-Z0-9+.-]*://})
              File.expand_path(uri, File.dirname(sdf_path))
            else
              raise "Unsupported template URI; resolve it before validation: #{uri}"
            end
    raise "Missing template resource: #{local}" unless File.file?(local)
    element.text = File.realpath(local)
    resolved << { 'original_uri' => uri, 'local_path' => File.realpath(local),
                  'sha256' => Digest::SHA256.file(local).hexdigest }
  end
  sdf_text = String.new
  REXML::Formatters::Default.new.write(model_xml, sdf_text)
  File.write(File.join(dir, 'template-resolved.sdf'), sdf_text)
  template = { 'model_sdf' => sdf_path, 'sha256' => Digest::SHA256.file(sdf_path).hexdigest,
               'resolved_resources' => resolved, 'private_source_pin' => pinned }
  entries.each do |entry|
    request = "sdf:#{quote.call(sdf_text)}, name:#{quote.call(entry.fetch('model'))}, allow_renaming:false, pose:{#{pose.call(entry)}}"
    commands << { 'service' => 'create', 'request_type' => 'gz.msgs.EntityFactory', 'request' => request, 'entity_name' => entry.fetch('model') }
  end
else
  entries.select { |entry| present.include?(entry['model']) }.each do |entry|
    commands << { 'service' => 'remove', 'request_type' => 'gz.msgs.Entity',
                  'request' => "name:#{quote.call(entry.fetch('model'))}, type:MODEL", 'entity_name' => entry.fetch('model') }
  end
end
# Private restoration only removes owned e7_* fixtures. Defaults are never set_pose targets.
plan = { 'scenario_id' => id, 'operation' => operation,
  'template_model' => template ? template.fetch('private_source_pin').fetch('source_top_level_model') : nil, 'creation_method' => 'cached_fuel_sdf',
  'template' => template, 'expected_added' => operation == '--spawn' ? entries : [],
  'expected_absent' => operation == '--spawn' ? [] : entries.map { |entry| entry.fetch('model') },
  'expected_defaults' => unchanged_defaults, 'default_mutation_forbidden' => true,
  'placement_tolerance_m' => 0.01, 'yaw_tolerance_rad' => 0.01, 'commands' => commands }
File.write(File.join(dir, 'plan.json'), JSON.pretty_generate(plan) + "\n")
File.open(File.join(dir, 'services.tsv'), 'w') do |list|
  commands.each_with_index do |command, index|
    prefix = format('service-%03d', index + 1)
    File.write(File.join(dir, prefix + '.request'), command.fetch('request') + "\n")
    list.puts [prefix, command.fetch('service'), command.fetch('request_type')].join("\t")
  end
end
