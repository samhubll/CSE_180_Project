#!/usr/bin/env bash
# Independent, preregistered Gazebo obstacle. Never used by production search.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
operation=${1:-}
if [[ $# != 1 || ( "$operation" != --spawn && "$operation" != --remove ) ]]; then
  printf 'Usage: bash scripts/temporary-obstacle.sh --spawn | --remove\n' >&2
  exit 2
fi
world=${CSE180_FIXTURE_WORLD:-warehouse}
[[ "$world" =~ ^[A-Za-z0-9_-]+$ ]] || { printf 'Use a simple world name.\n' >&2; exit 2; }
source "$project_dir/scripts/ros-env.bash"
for dependency in gz ruby timeout flock; do
  command -v "$dependency" >/dev/null || { printf 'Missing dependency: %s\n' "$dependency" >&2; exit 2; }
done
evidence_root="$project_dir/setup-logs/fixtures"
mkdir -p "$evidence_root"
exec 9>"$evidence_root/fixture.lock"
flock -n 9 || { printf 'Another fixture mutation is active.\n' >&2; exit 2; }
run_dir=$(mktemp -d "$evidence_root/$(date -u +%Y%m%dT%H%M%SZ)-${operation#--}-temporary-obstacle-XXXXXX")
owner_path="$evidence_root/temporary-obstacle-owner.json"
export CSE180_OBSTACLE_RUN="$run_dir" CSE180_OBSTACLE_OWNER="$owner_path"
export CSE180_OBSTACLE_OPERATION="$operation" CSE180_OBSTACLE_WORLD="$world"
{
  date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
  printf 'Invocation:'; printf ' %q' "$0" "$@"; printf '\n'
} >"$run_dir/command.txt"
finish()
{
  local result=$?
  trap - EXIT
  ruby -rjson -rtime -rdigest - "$result" <<'RUBY'
dir = ENV.fetch('CSE180_OBSTACLE_RUN')
rc = Integer(ARGV.fetch(0))
plan = File.join(dir, 'plan.json')
result = {schema_version: 1, scope: 'independent_validation_fixture_only',
  operation: ENV.fetch('CSE180_OBSTACLE_OPERATION'),
  world: ENV.fetch('CSE180_OBSTACLE_WORLD'), finished_at_utc: Time.now.utc.iso8601,
  exit_code: rc, native_obstacle_verification_passed: rc.zero?,
  mission_or_detector_success_claimed: false,
  plan: File.file?(plan) ? JSON.parse(File.read(plan)) : nil,
  snapshots: Dir.glob(File.join(dir, '*-pose.json')).sort.map { |p|
    {path: p, sha256: Digest::SHA256.file(p).hexdigest} }}
File.write(File.join(dir, 'result.json'), JSON.pretty_generate(result) + "\n")
puts "Obstacle #{rc.zero? ? 'verified' : 'FAILED'}; evidence: #{dir}"
RUBY
  exit "$result"
}
trap finish EXIT
snapshot()
{
  CSE180_FIXTURE_WORLD="$world" bash "$project_dir/scripts/scenario-fixture.sh" --snapshot "$1"
}
snapshot "$run_dir/before-pose.json"
ruby -rjson - "$operation" "$run_dir" "$owner_path" <<'RUBY'
operation, dir, owner_path = ARGV
name = 'Validation temporary transit barrier'
native = JSON.parse(File.read(File.join(dir, 'before-pose.json'))).fetch('pose')
matches = native.select { |p| p['name'] == name }
abort 'Ambiguous exact obstacle model name' if matches.size > 1
actual = matches.first
owner = File.file?(owner_path) ? JSON.parse(File.read(owner_path)) : nil
if operation == '--spawn'
  abort 'Refusing existing obstacle model name' if actual
  abort 'An earlier ownership entry remains; run --remove before retrying' if owner
elsif actual
  abort 'Refusing removal of unowned/replaced obstacle model' unless owner &&
    !owner['native_id'].nil? && owner['native_id'].to_s == actual.fetch('id').to_s &&
    owner['name'] == name && owner['world'] == ENV.fetch('CSE180_OBSTACLE_WORLD')
end
plan = {name: name, operation: operation, size_m: [0.4, 6.0, 1.0],
  center: {x: 2.3, y: -15.8, z: 0.5}, yaw_rad: 0.0,
  placement_tolerance_m: 0.01, yaw_tolerance_rad: 0.01,
  service_required: operation == '--spawn' || !actual.nil?,
  rationale: 'Map/route-only barrier across first-to-second aisle transit; no person truth.'}
if operation == '--spawn'
  sdf = <<~SDF
    <sdf version="1.9"><model name="#{name}"><static>true</static>
      <link name="barrier"><collision name="collision"><geometry><box><size>0.4 6.0 1.0</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>0.4 6.0 1.0</size></box></geometry>
        <material><ambient>0.9 0.3 0.1 1</ambient><diffuse>0.9 0.3 0.1 1</diffuse></material></visual></link>
    </model></sdf>
  SDF
  File.write(File.join(dir, 'obstacle.sdf'), sdf)
  request = "sdf:#{JSON.generate(sdf)}, name:#{JSON.generate(name)}, allow_renaming:false, pose:{position:{x:2.3,y:-15.8,z:0.5},orientation:{w:1}}"
else
  request = "name:#{JSON.generate(name)}, type:MODEL"
end
File.write(File.join(dir, 'service.request'), request + "\n")
File.write(File.join(dir, 'plan.json'), JSON.pretty_generate(plan) + "\n")
RUBY
service_required=$(ruby -rjson -e 'puts JSON.parse(File.read(ARGV.fetch(0))).fetch("service_required")' "$run_dir/plan.json")
if [[ "$service_required" == true ]]; then
  if [[ "$operation" == --spawn ]]; then service=create; request_type=gz.msgs.EntityFactory
  else service=remove; request_type=gz.msgs.Entity; fi
  request=$(cat "$run_dir/service.request")
  {
    date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
    printf 'timeout 12 gz service -s %q --reqtype %q --reptype gz.msgs.Boolean --timeout 5000 --req %q\n' \
      "/world/$world/$service" "$request_type" "$request"
  } >"$run_dir/service.command.txt"
  timeout 12 gz service -s "/world/$world/$service" --reqtype "$request_type" \
    --reptype gz.msgs.Boolean --timeout 5000 --req "$request" >"$run_dir/service.reply" 2>&1
  ruby - "$run_dir/service.reply" <<'RUBY'
abort 'Gazebo did not acknowledge true; inspect retained reply' unless
  File.read(ARGV.fetch(0)).match?(/^\s*data:\s*true\s*$/)
RUBY
  if [[ "$operation" == --spawn ]]; then
    ruby -rjson - "$owner_path" "$run_dir" "$world" <<'RUBY'
path, dir, world = ARGV
owner = {name: 'Validation temporary transit barrier', native_id: nil,
  world: world, created_by: dir}
File.write(path + '.tmp', JSON.pretty_generate(owner) + "\n")
File.rename(path + '.tmp', path)
RUBY
  fi
fi
verify()
{
  ruby -rjson - "$operation" "$1" "$run_dir/plan.json" "$owner_path" <<'RUBY'
operation, snapshot_path, plan_path, owner_path = ARGV
plan = JSON.parse(File.read(plan_path))
matches = JSON.parse(File.read(snapshot_path)).fetch('pose').select { |p| p['name'] == plan.fetch('name') }
abort 'Ambiguous exact obstacle name in native snapshot' if matches.size > 1
actual = matches.first
if operation == '--remove'
  abort 'Obstacle remains present' if actual
  File.delete(owner_path) if File.file?(owner_path)
  exit 0
end
abort 'Obstacle is absent despite acknowledgement' unless actual
owner = JSON.parse(File.read(owner_path))
id = actual.fetch('id')
abort 'Invalid native obstacle ID' unless Integer(id).positive?
abort 'Native obstacle ID changed during verification' if owner['native_id'] && owner['native_id'].to_s != id.to_s
owner['native_id'] = id
File.write(owner_path + '.tmp', JSON.pretty_generate(owner) + "\n")
File.rename(owner_path + '.tmp', owner_path)
p = actual.fetch('position', {})
q = actual.fetch('orientation', {})
xyz = %w[x y z].map { |axis| Float(p.fetch(axis, 0.0)) }
expected = %w[x y z].map { |axis| Float(plan.fetch('center').fetch(axis)) }
error = Math.sqrt(3.times.sum { |i| (xyz[i] - expected[i])**2 })
x, y, z, w = %w[x y z w].map { |axis| Float(q.fetch(axis, axis == 'w' ? 1.0 : 0.0)) }
abort 'Invalid native quaternion' unless [x, y, z, w].all?(&:finite?) &&
  (x*x + y*y + z*z + w*w - 1.0).abs <= 0.001
yaw = Math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
yaw_error = Math.atan2(Math.sin(yaw), Math.cos(yaw)).abs
abort "Wrong native obstacle pose: #{error} m, #{yaw_error} rad" unless
  error.finite? && yaw_error.finite? && error <= plan.fetch('placement_tolerance_m') &&
  yaw_error <= plan.fetch('yaw_tolerance_rad')
RUBY
}
for attempt in 1 2 3 4 5 6 7 8; do
  after="$run_dir/after-$(printf '%02d' "$attempt")-pose.json"
  if snapshot "$after" && verify "$after" >"$after.verification.txt" 2>&1; then exit 0; fi
  sleep 0.2
done
printf 'Native obstacle state did not verify in bounded attempts.\n' >&2
exit 1
