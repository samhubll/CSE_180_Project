#!/usr/bin/env bash
# Independent Gazebo validation fixtures. Never called by detector or mission.
# Catalog truth is read only here; it is not a production navigation input.
set -eo pipefail
project_dir='/MRTP/CSE180/src/CSE_180_Project'
private_dir='/tmp/cse180-e7-private-fixtures-20261202'
catalog="$private_dir/private-catalog.json"
world=${CSE180_FIXTURE_WORLD:-warehouse}
if [[ ! "$world" =~ ^[A-Za-z0-9_-]+$ ]]; then
  printf 'Use a simple Gazebo world name.\n' >&2; exit 2
fi
usage()
{
  printf 'Usage: bash /tmp/cse180-e7-private-fixtures-20261202/private-fixture.sh --spawn SCENARIO_ID | --remove SCENARIO_ID | --restore-defaults | --snapshot NEW.json\n'
}
operation=${1:-}
scenario=${2:-}
case "$operation" in
  --spawn|--remove) [[ $# == 2 ]] || { usage >&2; exit 2; } ;;
  --restore-defaults) [[ $# == 1 ]] || { usage >&2; exit 2; }; scenario=default-world ;;
  --snapshot) [[ $# == 2 ]] || { usage >&2; exit 2; } ;;
  --help|-h) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
source "$project_dir/scripts/ros-env.bash"
for dependency in gz ruby timeout sha256sum flock; do
  command -v "$dependency" >/dev/null || { printf 'Missing fixture dependency: %s\n' "$dependency" >&2; exit 2; }
done

snapshot()
{
  local output=$1
  if [[ -e "$output" || -e "$output.raw" || -e "$output.stderr" || -e "$output.command.txt" ]]; then
    printf 'Refusing to replace snapshot evidence: %s\n' "$output" >&2; return 2
  fi
  mkdir -p -- "$(dirname -- "$output")"
  {
    date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
    printf 'timeout 8 gz topic -e -t /world/%q/pose/info -n 1 --json-output\n' "$world"
  } > "$output.command.txt"
  timeout 8 gz topic -e -t "/world/$world/pose/info" -n 1 --json-output \
    > "$output.raw" 2> "$output.stderr" || return "$?"
  ruby -rjson - "$output.raw" "$output" <<'RUBY'
input, output = ARGV
# --num can receive a second complete message during shutdown. Keep the exact
# first native message and retain the complete original byte stream beside it.
line = File.foreach(input).find { |value| value.lstrip.start_with?('{') }
abort 'No native Gazebo pose JSON received' unless line
value = JSON.parse(line)
abort 'Malformed native pose snapshot' unless value['pose'].is_a?(Array) && value['header'].is_a?(Hash)
File.write(output, JSON.pretty_generate(value) + "\n")
RUBY
}
if [[ "$operation" == --snapshot ]]; then
  snapshot "$(realpath -m -- "$scenario")"
  exit "$?"
fi
if [[ ! "$scenario" =~ ^[a-zA-Z0-9_-]+$ ]]; then
  printf 'Use a catalog scenario ID.\n' >&2; exit 2
fi
mkdir -p "$private_dir/evidence"
exec 9>"$private_dir/evidence/e7-fixture.lock"
flock -n 9 || { printf 'Another fixture mutation is active.\n' >&2; exit 2; }
export CSE180_FIXTURE_OWNERSHIP="$private_dir/evidence/owned-e7-entities.json"
run_dir=$(mktemp -d "$private_dir/evidence/$(date -u +%Y%m%dT%H%M%SZ)-${operation#--}-$scenario-XXXXXX" 2>/dev/null) || {
  mkdir -p "$private_dir/evidence"
  run_dir=$(mktemp -d "$private_dir/evidence/$(date -u +%Y%m%dT%H%M%SZ)-${operation#--}-$scenario-XXXXXX")
}
export CSE180_FIXTURE_RUN="$run_dir"
export CSE180_FIXTURE_CATALOG="$catalog"
export CSE180_FIXTURE_OPERATION="$operation"
export CSE180_FIXTURE_SCENARIO="$scenario"
export CSE180_FIXTURE_WORLD="$world"
{
  date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
  printf 'Invocation:'; printf ' %q' "$0" "$@"; printf '\n'
} > "$run_dir/command.txt"
finish()
{
  local result=$?
  trap - EXIT
  ruby -rjson -rdigest -rtime - "$result" <<'RUBY'
rc = Integer(ARGV.fetch(0))
dir = ENV.fetch('CSE180_FIXTURE_RUN')
plan_path = File.join(dir, 'plan.json')
plan = File.file?(plan_path) ? JSON.parse(File.read(plan_path)) : nil
snapshots = Dir.glob(File.join(dir, '*-pose.json')).sort.map do |path|
  { 'path' => path, 'sha256' => Digest::SHA256.file(path).hexdigest }
end
result = { 'schema_version' => 1, 'scope' => 'private_E7_validation_fixture_only_not_acceptance',
  'operation' => ENV.fetch('CSE180_FIXTURE_OPERATION'),
  'scenario_id' => ENV.fetch('CSE180_FIXTURE_SCENARIO'),
  'world' => ENV.fetch('CSE180_FIXTURE_WORLD'), 'finished_at_utc' => Time.now.utc.iso8601,
  'catalog_sha256' => Digest::SHA256.file(ENV.fetch('CSE180_FIXTURE_CATALOG')).hexdigest,
  'exit_code' => rc, 'native_pose_verification_passed' => rc.zero?,
  'mission_or_detector_success_claimed' => false, 'plan' => plan, 'snapshots' => snapshots,
  'service_replies' => Dir.glob(File.join(dir, '*.reply')).sort }
File.write(File.join(dir, 'result.json'), JSON.pretty_generate(result) + "\n")
puts "Fixture #{rc.zero? ? 'verified' : 'FAILED'}; evidence: #{dir}"
exit rc
RUBY
  exit "$result"
}
trap finish EXIT
snapshot "$run_dir/before-pose.json"
# Generate protobuf requests as data files. No shell eval or unquoted catalog
# interpolation is used. The fixture names and poses come from this catalog.
ruby -rjson -ruri -rrexml/document -rdigest -rpathname - "$catalog" "$scenario" "$operation" "$run_dir" <<'RUBY'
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
RUBY
while IFS=$'\t' read -r prefix service request_type; do
  [[ -n "$prefix" ]] || continue
  request=$(cat "$run_dir/$prefix.request")
  {
    date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
    printf 'timeout 12 gz service -s %q --reqtype %q --reptype gz.msgs.Boolean --timeout 5000 --req %q\n' \
      "/world/$world/$service" "$request_type" "$request"
  } > "$run_dir/$prefix.command.txt"
  timeout 12 gz service -s "/world/$world/$service" --reqtype "$request_type" \
    --reptype gz.msgs.Boolean --timeout 5000 --req "$request" \
    > "$run_dir/$prefix.reply" 2>&1
  ruby - "$run_dir/$prefix.reply" <<'RUBY'
abort 'Gazebo service did not acknowledge true; inspect retained reply' unless
  File.read(ARGV.fetch(0)).match?(/^\s*data:\s*true\s*$/)
RUBY
  ruby -rjson - "$run_dir/plan.json" "$prefix" <<'RUBY'
plan_path, prefix = ARGV
index = Integer(prefix.delete_prefix('service-'), 10) - 1
command = JSON.parse(File.read(plan_path)).fetch('commands').fetch(index)
path = ENV.fetch('CSE180_FIXTURE_OWNERSHIP')
owners = File.file?(path) ? JSON.parse(File.read(path)) : {}
if command['service'] == 'create'
  owners[command.fetch('entity_name')] = { 'created_by' => ENV.fetch('CSE180_FIXTURE_RUN'),
    'scenario_id' => ENV.fetch('CSE180_FIXTURE_SCENARIO'), 'native_id' => nil }
  File.write(path + '.tmp', JSON.pretty_generate(owners) + "\n")
  File.rename(path + '.tmp', path)
end
RUBY
done < "$run_dir/services.tsv"
verify()
{
  ruby -rjson - "$run_dir/plan.json" "$1" <<'RUBY'
plan_path, snapshot_path = ARGV
plan = JSON.parse(File.read(plan_path))
poses = JSON.parse(File.read(snapshot_path)).fetch('pose').to_h { |pose| [pose.fetch('name', ''), pose] }
errors = []
plan.fetch('expected_absent').each { |name| errors << "still present: #{name}" if poses.key?(name) }
(plan.fetch('expected_added') + plan.fetch('expected_defaults')).each do |expected|
  actual = poses[expected.fetch('model')]
  if actual.nil?
    errors << "absent: #{expected['model']}"
    next
  end
  if expected.key?('native_id') && actual.fetch('id').to_s != expected.fetch('native_id').to_s
    errors << "Original default native ID changed: #{expected['model']}"
  end
  p = actual.fetch('position', {})
  q = actual.fetch('orientation', {})
  xyz = %w[x y z].map { |axis| Float(p.fetch(axis, 0.0)) }
  desired = %w[x y z].map { |axis| Float(expected.fetch(axis)) }
  position_error = Math.sqrt(3.times.sum { |i| (xyz[i] - desired[i])**2 })
  x, y, z, w = %w[x y z w].map { |axis| Float(q.fetch(axis, axis == 'w' ? 1.0 : 0.0)) }
  yaw = Math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
  yaw_error = Math.atan2(Math.sin(yaw - expected.fetch('yaw')), Math.cos(yaw - expected.fetch('yaw'))).abs
  errors << "placement error #{expected['model']}: #{position_error}m, #{yaw_error}rad" unless
    position_error.finite? && yaw_error.finite? && position_error <= plan.fetch('placement_tolerance_m') &&
    yaw_error <= plan.fetch('yaw_tolerance_rad')
end
unless errors.empty?
  warn errors.join("\n")
  exit 1
end
RUBY
}
# Service true means accepted, not yet spawned/removed. Independently verify
# native state, retaining each retry rather than replacing prior evidence.
for attempt in 1 2 3 4 5 6 7 8; do
  after="$run_dir/after-$(printf '%02d' "$attempt")-pose.json"
  if snapshot "$after" && verify "$after" > "$after.verification.txt" 2>&1; then
    ruby -rjson - "$run_dir/plan.json" "$after" <<'RUBY'
plan_path, snapshot_path = ARGV
plan = JSON.parse(File.read(plan_path))
poses = JSON.parse(File.read(snapshot_path)).fetch('pose').to_h { |entry| [entry.fetch('name', ''), entry] }
path = ENV.fetch('CSE180_FIXTURE_OWNERSHIP')
owners = File.file?(path) ? JSON.parse(File.read(path)) : {}
plan.fetch('expected_added').each { |entry| owners.fetch(entry.fetch('model'))['native_id'] = poses.fetch(entry.fetch('model')).fetch('id') }
plan.fetch('expected_absent').each { |name| owners.delete(name) }
File.write(path + '.tmp', JSON.pretty_generate(owners) + "\n")
File.rename(path + '.tmp', path)
RUBY
    exit 0
  fi
  # Only orchestration waits; this script never publishes a velocity or goal.
  sleep 0.2
done
printf 'Native placement/removal did not verify within the bounded attempts.\n' >&2
exit 1
