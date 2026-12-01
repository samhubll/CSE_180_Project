#!/usr/bin/env bash
# One owned mission, optional owned detector, and explicit source identity.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$project_dir/scripts/ros-env.bash"
mission_mode=${1:-full}
case "$mission_mode" in full|smoke) ;; *) printf 'Usage: %s [full|smoke] [NEW_RESULT.json] [ROS arguments]\n' "$0" >&2; exit 2 ;; esac
if (($#)); then shift; fi
mission_output=${1:-"$project_dir/setup-logs/mission/$(date -u +%Y%m%dT%H%M%SZ)/result.json"}
if (($#)); then shift; fi
mission_output=$(realpath -m -- "$mission_output")
for artifact in "$mission_output" "$mission_output".*; do
  if [[ -e "$artifact" ]]; then
    printf 'Refusing to replace mission evidence: %s\n' "$artifact" >&2; exit 2
  fi
done
mkdir -p -- "$(dirname -- "$mission_output")"
exec 9>/tmp/cse180-project-mission.lock
flock -n 9 || { printf 'A project mission wrapper is already active.\n' >&2; exit 2; }
if pgrep -f '[l]ib/search/search' >/dev/null; then
  printf 'Stop the existing search/perception process before starting a mission.\n' >&2; exit 2
fi
owned_detector=
owned_mission=
cleanup()
{
  trap - INT TERM EXIT
  if [[ -n "$owned_mission" ]] && kill -0 "$owned_mission" 2>/dev/null; then
    kill -TERM -- "-$owned_mission" 2>/dev/null || true
    wait "$owned_mission" 2>/dev/null || true
  fi
  if [[ -n "$owned_detector" ]] && kill -0 "$owned_detector" 2>/dev/null; then
    kill -TERM -- "-$owned_detector" 2>/dev/null || true
    wait "$owned_detector" 2>/dev/null || true
  fi
}
trap cleanup INT TERM EXIT
if ! pgrep -f '[l]ib/detector/detector' >/dev/null; then
  setsid "$CSE180_WS/install/detector/lib/detector/detector" --ros-args \
    -p use_sim_time:=true -p confidence_threshold:=0.5 -p cpu_threads:=1 \
    -p inference_size:=640 -p max_rate_hz:=2.0 -p log_performance:=true \
    >"$mission_output.detector.log" 2>&1 &
  owned_detector=$!
fi
# One CLI startup obtains a typed snapshot. On this Windows/9p environment,
# separate ten-second CLI invocations sometimes expired before reading a value.
detector_verified=false
for attempt in 1 2; do
  parameter_snapshot="$mission_output.detector-parameters-$attempt.yaml"
  if ! timeout --signal=TERM --kill-after=5 45 ros2 param dump /person_detector \
    --timeout 10 >"$parameter_snapshot" 2>"$parameter_snapshot.stderr"; then
    continue
  fi
  if ruby -ryaml -rjson -rdigest - "$parameter_snapshot" "$mission_output.detector-profile.json" <<'RUBY'
begin
  parameters = YAML.safe_load(File.read(ARGV.fetch(0))).fetch('/person_detector').fetch('ros__parameters')
  expected = {'use_sim_time' => true, 'confidence_threshold' => 0.5,
              'cpu_threads' => 1, 'inference_size' => 640,
              'max_rate_hz' => 2.0, 'device' => 'cpu'}
  mismatches = expected.reject { |name, value| parameters[name] == value }
  raise "Detector settings differ: #{mismatches.keys.join(', ')}" unless mismatches.empty?
  model = File.expand_path(parameters.fetch('model_path'))
  raise "Missing detector weights: #{model}" unless File.file?(model)
  checksum = Digest::SHA256.file(model).hexdigest
  measured_weights = 'f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36'
  raise 'Detector weights differ from the measured YOLOv8n profile' unless checksum == measured_weights
  File.write(ARGV.fetch(1), JSON.pretty_generate({parameters: parameters,
    model_path: model, weights_sha256: checksum, verified: true}) + "\n")
rescue StandardError => error
  warn "Detector preflight: #{error.message}"
  exit 1
end
RUBY
  then
    detector_verified=true
    break
  fi
done
if [[ "$detector_verified" != true ]]; then
  printf 'Detector settings could not be verified; inspect %s.detector-parameters-*.yaml and stderr.\n' \
    "$mission_output" >&2
  exit 1
fi
identity=$(ruby "$project_dir/scripts/acceptance-results.rb" --identity)
printf 'Running %s mission; result: %s\nLog: %s.mission.log\nSource identity: %s\n' \
  "$mission_mode" "$mission_output" "$mission_output" "$identity"
setsid "$CSE180_WS/install/search/lib/search/search" --ros-args \
  -p use_sim_time:=true -p mission_mode:="$mission_mode" \
  -p source_identity:="$identity" -p mission_output:="$mission_output" \
  -p min_confidence:=0.5 -p log_measurements:=true "$@" \
  >"$mission_output.mission.log" 2>&1 &
owned_mission=$!
set +e
wait "$owned_mission"
result=$?
set -e
owned_mission=
tail -n 5 "$mission_output.mission.log"
exit "$result"
