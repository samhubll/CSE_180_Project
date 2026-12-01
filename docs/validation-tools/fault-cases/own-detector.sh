#!/usr/bin/env bash
# Candidate only: root must review before execution. Own one persistent detector.
set -euo pipefail
[[ $# == 2 && $1 == --acknowledge-gazebo-validation ]] || { echo 'Usage: own-detector.sh --acknowledge-gazebo-validation NEW_DIRECTORY' >&2; exit 2; }
run=$2
[[ ! -e "$run" ]] || { echo 'Preserve existing detector evidence' >&2; exit 2; }
mkdir -m 700 -p -- "$run"
fault_cases_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$fault_cases_dir/common.bash"
helper=$fault_cases_dir/helpers.rb
pgrep -f '[l]ib/detector/detector' > "$run/existing-detectors.txt" && { echo 'Existing detector: do not duplicate it' >&2; exit 2; }
identity=$(ruby "$CSE180_PROJECT_ROOT/scripts/acceptance-results.rb" --identity)
printf '%s\n' "$identity" > "$run/source-context.txt"
sha256sum "${BASH_SOURCE[0]}" "$fault_cases_dir/common.bash" "$helper" /opt/cse180-models/yolov8n.pt "$CSE180_WS/install/detector/lib/detector/detector" > "$run/input-sha256.txt"
owned_pid=
cleanup() {
 trap - INT TERM EXIT
 if [[ -n "$owned_pid" ]] && kill -0 "$owned_pid" 2>/dev/null; then
  kill -CONT "$owned_pid" 2>/dev/null || true
  kill -TERM "$owned_pid" 2>/dev/null || true
  for step in {1..100}; do kill -0 "$owned_pid" 2>/dev/null || break; sleep 0.1; done
  if kill -0 "$owned_pid" 2>/dev/null; then kill -KILL "$owned_pid" 2>/dev/null || true; fi
  local detector_rc; if wait "$owned_pid"; then detector_rc=0; else detector_rc=$?; fi
  printf '%s\n' "$detector_rc" > "$run/detector.exit"
 fi
}
trap cleanup INT TERM EXIT
setsid "$CSE180_WS/install/detector/lib/detector/detector" --ros-args \
 -p use_sim_time:=true -p confidence_threshold:=0.5 -p cpu_threads:=1 \
 -p inference_size:=640 -p max_rate_hz:=2.0 -p device:=cpu -p log_performance:=true \
 > "$run/detector.log" 2>&1 &
owned_pid=$!
printf '%s\n' "$owned_pid" > "$run/detector.pid"
ruby "$helper" process "$owned_pid" "$run/detector-process.json"
printf 'Persistent owned detector PID %s; keep this owner running across fault cases.\n' "$owned_pid"
if wait "$owned_pid"; then rc=0; else rc=$?; fi
printf '%s\n' "$rc" > "$run/detector.exit"
owned_pid=
exit "$rc"
