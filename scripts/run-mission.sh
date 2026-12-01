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
if [[ -e "$mission_output" || -e "$mission_output.events.jsonl" ]]; then
  printf 'Refusing to replace mission evidence: %s\n' "$mission_output" >&2; exit 2
fi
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
assert_detector_parameter()
{
  local name=$1 expected=$2 value=
  for attempt in 1 2 3; do
    value=$(timeout 10 ros2 param get /person_detector "$name" 2>/dev/null | awk 'NF {v=$NF} END {print v}') || true
    if [[ "$value" == "$expected" ]]; then return 0; fi
  done
  printf 'Detector parameter %s must be %s; observed %s. Stop/change the detector before starting.\n' \
    "$name" "$expected" "$value" >&2
  return 1
}
assert_detector_parameter use_sim_time True
assert_detector_parameter confidence_threshold 0.5
assert_detector_parameter cpu_threads 1
assert_detector_parameter inference_size 640
assert_detector_parameter max_rate_hz 2.0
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
