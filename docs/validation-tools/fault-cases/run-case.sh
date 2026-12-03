#!/usr/bin/env bash
# PREPARED CANDIDATE ONLY. No acceptance record is written by this script.
set -euo pipefail
usage() {
 echo 'Usage: run-case.sh --acknowledge-gazebo-validation F1|F2|F3|F5|F6|F7-service|F7-sigint NEW_DIR PERSISTENT_DETECTOR_DIR [SMOKE_START_INDEX] [DEPTH_PID_FOR_F3]' >&2
 exit 2
}
[[ $# -ge 4 && $# -le 6 && $1 == --acknowledge-gazebo-validation ]] || usage
profile=$2; run=$3; detector_dir=$4
case "$profile" in F1|F2|F3|F5|F6|F7-service|F7-sigint) ;; *) usage ;; esac
index=${5:-0}
if [[ $# -lt 5 && $profile =~ ^(F5|F7-service|F7-sigint)$ ]]; then index=1; fi
[[ $index =~ ^[0-9]+$ ]] || usage
depth_pid=${6:-}
[[ $profile != F3 || $depth_pid =~ ^[1-9][0-9]*$ ]] || usage
[[ ! -e "$run" ]] || { echo 'Refusing existing evidence directory' >&2; exit 2; }
mkdir -m 700 -p -- "$run"
run=$(realpath -- "$run"); detector_dir=$(realpath -- "$detector_dir")
fault_cases_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$fault_cases_dir/common.bash"
helper=$fault_cases_dir/helpers.rb
observer=${validation_tools}/stop_action_collector
cancel_client=${validation_tools}/cancel_mission
history_probe=${validation_tools}/environment_history_probe
search_bin="$CSE180_WS/install/search/lib/search/search"
for path in "$observer" "$cancel_client" "$history_probe" "$search_bin" "$CSE180_WS/install/search/lib/search/validation_fault"; do
 [[ -x "$path" ]] || { echo "Missing reviewed C++ executable: $path" >&2; exit 2; }
done
exec 9>/tmp/cse180-project-mission.lock
flock -n 9 || { echo 'Another project mission owns the simulator' >&2; exit 2; }
if pgrep -f '[l]ib/search/search' > "$run/existing-search.txt"; then echo 'Existing search process; do not compete' >&2; exit 2; fi
identity=$(ruby "$CSE180_PROJECT_ROOT/scripts/acceptance-results.rb" --identity)
rg -q -F "$identity" "$CSE180_WS/build/search/source_identity.cpp" || { echo 'Build identity differs; build through the documented script first' >&2; exit 2; }
[[ "$identity" == "$(cat "$detector_dir/source-context.txt")" ]] || { echo 'Persistent detector source context differs' >&2; exit 2; }
detector_pid=$(cat "$detector_dir/detector.pid")
ruby "$helper" verify-process "$detector_pid" "$detector_dir/detector-process.json" detector
ruby "$helper" process "$detector_pid" "$run/detector-process.json"
# Check actual real inference, not only constructor parameters. The owner must
# have reached at least one PERFORMANCE record before any mission starts.
ruby -rjson - "$detector_dir/detector.log" "$run/detector-performance-before.json" <<'RUBY'
line=File.readlines(ARGV[0]).reverse.find{|l|l.include?('PERFORMANCE ')} or abort 'No real inference yet'
j=JSON.parse(line.split('PERFORMANCE ',2)[1]);abort 'Unexpected detector profile' unless j['confidence_threshold']==0.5&&j['cpu_threads_actual']==1&&j['inference_size']==640&&j['max_rate_hz']==2.0&&j['device']=='cpu'
File.open(ARGV[1],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(j)}
RUBY
if [[ "$profile" == F3 ]]; then
 ruby "$helper" process "$depth_pid" "$run/depth-process.json"
 ruby "$helper" verify-process "$depth_pid" "$run/depth-process.json" depth
fi
expected_terminal=succeeded; expected_mission=failed
case "$profile" in F1) expected_terminal=aborted ;; F5) expected_terminal=canceled ;; F7-service|F7-sigint) expected_terminal=canceled;expected_mission=cancelled ;; esac
ruby "$helper" manifest "$run" "$profile" "$identity" "$index" navigate "$expected_terminal" "$expected_mission" "$run/detector-process.json" "$run/depth-process.json"
capture_amcl_profile "$run"
sha256sum "${BASH_SOURCE[0]}" "$fault_cases_dir/common.bash" "$helper" "$observer" "$cancel_client" "$history_probe" "$search_bin" "$CSE180_WS/install/search/lib/search/validation_fault" > "$run/input-sha256.txt"
mission_pid=; observer_pid=; history_pid=; guard_pid=; fixture_pid=
stop_pid=; stop_record=; stopped_by_us=false; paused_by_us=false; clean_exit=false
record() { ruby "$helper" record "$run/injection.jsonl" "$1" "$run"; }
alive() {
 local pid=${1:-} state
 [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null || return 1
 # The child may disappear between kill -0 and reading /proc. Recheck PID
 # presence after an unavailable state; keep waiting if it is still present.
 if state=$(ruby "$helper" state "$pid" 2>/dev/null) && [[ -n "$state" ]]; then
  [[ "$state" != Z && "$state" != X ]]
 else
  kill -0 "$pid" 2>/dev/null
 fi
}
wait_owned() {
 local pid=$1 seconds=$2 destination=$3 began=$SECONDS
 while alive "$pid" && (( SECONDS-began < seconds )); do sleep 0.1; done
 if alive "$pid"; then printf 'unverified_timeout\n' > "$destination";return 1;fi
 local rc
 if wait "$pid"; then rc=0; else rc=$?; fi
 printf '%s\n' "$rc" > "$destination";return 0
}
world_control() {
 local value=$1 label=$2
 record "${label}_command"
 timeout --signal=TERM --kill-after=2 8 gz service -s /world/warehouse/control \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 \
  --req "pause:$value" > "$run/$label.reply" 2>&1
 ruby - "$run/$label.reply" <<'RUBY'
abort 'World control did not acknowledge true' unless File.read(ARGV[0]).match?(/^\s*data:\s*true\s*$/)
RUBY
 record "${label}_acknowledged"
}
restore_faults() {
 if [[ "$stopped_by_us" == true ]]; then
  ruby "$helper" verify-process "$stop_pid" "$stop_record" "$( [[ "$profile" == F2 ]] && echo detector || echo depth )" || return 1
  record CONT_command
  kill -CONT "$stop_pid"
  for step in {1..40}; do [[ "$(ruby "$helper" state "$stop_pid")" != T ]] && break;sleep 0.05;done
  [[ "$(ruby "$helper" state "$stop_pid")" != T ]] || return 1
  record CONT_state_verified
  ruby "$helper" process "$stop_pid" "$run/restored-process.json"
  stopped_by_us=false
 fi
 if [[ "$paused_by_us" == true ]]; then
  world_control false unpause
  paused_by_us=false
 fi
}
cleanup() {
 local original=$?
 trap - INT TERM EXIT
 set +e
 restore_faults
 # Restoration precedes cancellation: a STOPped Python detector is never owned
 # by this mission, and cannot deadlock mission-wrapper detector shutdown.
 if alive "$mission_pid"; then
  if [[ ! -e "$run/emergency-cancel-request.json" ]]; then
   "$cancel_client" --ros-args -p use_sim_time:=true -p start_type_description_service:=false \
    -p acknowledge_validation:=true -p source_identity:="$identity" \
    -p wall_timeout_sec:=5.0 -p output_path:="$run/emergency-cancel-request.json" \
    > "$run/emergency-cancel.log" 2>&1
   printf '%s\n' "$?" > "$run/emergency-cancel.exit"
  fi
  kill -INT "$mission_pid" 2>/dev/null
  wait_owned "$mission_pid" 15 "$run/aborted-mission.exit"
  if alive "$mission_pid"; then
   printf 'Owned search did not exit after cancellation; root must resolve live goals. PID %s\n' "$mission_pid" > "$run/NEEDS_ROOT_INTERVENTION.txt"
  fi
 fi
 for name in history fixture guard; do
  case "$name" in history) pid=$history_pid ;; fixture) pid=$fixture_pid ;; guard) pid=$guard_pid ;; esac
  if alive "$pid"; then kill -TERM "$pid";wait_owned "$pid" 6 "$run/aborted-$name.exit";fi
 done
 if alive "$observer_pid"; then
  # On an aborted setup, TERM finalizes missing proof as UNVERIFIED/FAIL.
  # The normal path uses INT only after an actual post-result zero guard.
  kill -TERM "$observer_pid";wait_owned "$observer_pid" 6 "$run/aborted-observer.exit"
 fi
 if [[ "$clean_exit" != true ]]; then
  printf 'Orchestration interrupted/failed; no acceptance claim. Original exit %s\n' "$original" > "$run/ORCHESTRATION_INCOMPLETE.txt"
 fi
 exit "$original"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid "$observer" --ros-args -r __node:=fault_stop_observer \
 -p use_sim_time:=true -p start_type_description_service:=false \
 -p source_identity:="$identity" -p expected_action:=navigate \
 -p expected_terminal:="$expected_terminal" -p expected_mission_status:="$expected_mission" \
 -p duration_wall_sec:=360.0 -p minimum_zero_sim_sec:=3.0 \
 -p output_path:="$run/observer.json" > "$run/observer.log" 2>&1 &
observer_pid=$!; printf '%s\n' "$observer_pid" > "$run/observer.pid"
ruby "$helper" wait observer-clock "$run" 15 "$run/observer-armed.json"
setsid "$history_probe" --ros-args -r __node:=fault_source_history \
 -p use_sim_time:=true -p duration_wall_sec:=360.0 -p require_motion:=false \
 -p warmup_sim_sec:=0.5 -p source_identity:="$identity" -p output_path:="$run/source-history.json" \
 > "$run/source-history.log" 2>&1 &
history_pid=$!;printf '%s\n' "$history_pid" > "$run/history.pid"
extra=(); goal_timeout=60.0
if [[ "$profile" == F1 ]]; then
 extra=(-p acknowledge_validation:=true -p 'validation_goal_override:=[1000.0,1000.0,0.0]');goal_timeout=10.0
fi
setsid "$search_bin" --ros-args -p use_sim_time:=true -p mission_mode:=smoke \
 -p source_identity:="$identity" -p mission_output:="$run/mission.json" \
 -p min_confidence:=0.5 -p log_measurements:=true -p smoke_waypoints:=1 \
 -p smoke_start_index:="$index" -p readiness_wall_timeout_sec:=90.0 \
 -p goal_wall_timeout_sec:="$goal_timeout" -p spin_wall_timeout_sec:=30.0 \
 -p view_wall_timeout_sec:=20.0 -p max_action_attempts:=2 "${extra[@]}" \
 > "$run/mission.log" 2>&1 &
mission_pid=$!;printf '%s\n' "$mission_pid" > "$run/mission.pid"
ruby "$helper" process "$mission_pid" "$run/mission-process.json"
case "$profile" in
 F1)
  ruby "$helper" wait unreachable-started "$run" 150 "$run/onset-condition.json"
  record unreachable_goal_observed
  ;;
 F2|F3)
  ruby "$helper" wait first-settling "$run" 220 "$run/onset-condition.json"
  if [[ "$profile" == F2 ]]; then stop_pid=$detector_pid;stop_record=$run/detector-process.json;role=detector;else stop_pid=$depth_pid;stop_record=$run/depth-process.json;role=depth;fi
  ruby "$helper" verify-process "$stop_pid" "$stop_record" "$role"
  record STOP_command
  stopped_by_us=true;kill -STOP "$stop_pid"
  for step in {1..40}; do [[ "$(ruby "$helper" state "$stop_pid")" == T ]] && break;sleep 0.05;done
  [[ "$(ruby "$helper" state "$stop_pid")" == T ]]
  record STOP_state_verified
  ;;
 F5)
  ruby "$helper" wait active-navigation "$run" 180 "$run/onset-condition.json"
  paused_by_us=true;world_control true pause
  # Holding a declared fault duration is not the onset criterion. The actual
  # EXECUTING goal above is observed; the raw clock gap is checked afterward.
  ruby -e 'deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+6.0; sleep 0.05 while Process.clock_gettime(Process::CLOCK_MONOTONIC)<deadline'
  restore_faults
  ;;
 F6)
  ruby "$helper" wait first-settling "$run" 220 "$run/onset-condition.json"
  record covariance_fixture_started
  setsid "$CSE180_WS/install/search/lib/search/validation_fault" --ros-args \
   -p use_sim_time:=true -p acknowledge_validation:=true -p mode:=uncertain_localization \
   -p duration_wall_sec:=2.0 -p amcl_topic:=/amcl_pose -p amcl_source_node:=amcl \
   -p source_identity:="$identity" -p output_path:="$run/localization-fixture.json" \
   > "$run/localization-fixture.log" 2>&1 &
  fixture_pid=$!;printf '%s\n' "$fixture_pid" > "$run/fixture.pid"
  wait_owned "$fixture_pid" 24 "$run/localization-fixture.exit"
  fixture_pid=
  ruby -rjson -e 'j=JSON.parse(File.read(ARGV[0]));abort "No actual uncertainty injection" unless j["status"]=="fault_injected"&&j["messages_published"].to_i>0&&j["owned_publisher_released"]' "$run/localization-fixture.json"
  record covariance_fixture_released
  ;;
 F7-service)
  ruby "$helper" wait active-navigation "$run" 180 "$run/onset-condition.json"
  record cancel_service_command
  set +e
  "$cancel_client" --ros-args -p use_sim_time:=true -p start_type_description_service:=false \
   -p acknowledge_validation:=true -p source_identity:="$identity" \
   -p wall_timeout_sec:=5.0 -p output_path:="$run/cancel-request.json" > "$run/cancel-request.log" 2>&1
  printf '%s\n' "$?" > "$run/cancel-request.exit"
  set -e
  [[ "$(cat "$run/cancel-request.exit")" == 0 ]] || { echo "Cancellation request did not acknowledge; preserve failure" >&2;exit 1; }
  ;;
 F7-sigint)
  ruby "$helper" wait active-navigation "$run" 180 "$run/onset-condition.json"
  ruby "$helper" verify-process "$mission_pid" "$run/mission-process.json" mission
  record SIGINT_owned_search_command
  kill -INT "$mission_pid"
  ;;
esac
ruby "$helper" wait mission-result "$run" 160 "$run/terminal-observed.json"
# Preserve source-loss observations BEFORE resuming STOPped inputs.
if alive "$history_pid"; then record history_TERM_command;kill -TERM "$history_pid";fi
# A finalized JSON file does not prove that the C++ collector has retired.
# Keep its interrupted result intact and bound the real process wait separately.
record history_retirement_wait_started
wait_owned "$history_pid" 8 "$run/source-history.exit"
record history_retirement_wait_completed
history_pid=
restore_faults
wait_owned "$mission_pid" 12 "$run/mission.exit"
mission_pid=
# A second observer intentionally lacks a new action/result. Its UNVERIFIED
# overall status is retained; ONLY its actual fresh post-result odometry is
# used to decide when finalizing the primary observer is justified.
zero_verified=false
for guard_seconds in 10.0 30.0; do
 tag=${guard_seconds%.*}
 setsid "$observer" --ros-args -r __node:=fault_post_result_guard \
  -p use_sim_time:=true -p start_type_description_service:=false -p source_identity:="$identity" \
  -p expected_action:=navigate -p expected_terminal:="$expected_terminal" \
  -p expected_mission_status:="$expected_mission" -p duration_wall_sec:="$guard_seconds" \
  -p minimum_zero_sim_sec:=3.0 -p output_path:="$run/zero-guard-$tag.json" \
  > "$run/zero-guard-$tag.log" 2>&1 &
 guard_pid=$!
 wait_owned "$guard_pid" "$((tag+8))" "$run/zero-guard-$tag.exit"
 guard_pid=
 if ruby "$helper" zero-guard "$run/mission.json" "$run/zero-guard-$tag.json" "$run/zero-proof-$tag.json"; then zero_verified=true;break;fi
done
[[ "$zero_verified" == true ]] || { echo 'No actual >=3sim fresh stopped data; do not SIGINT/finalize as a passing observer' >&2;exit 1; }
record independent_zero_window_verified
if alive "$observer_pid"; then kill -INT "$observer_pid";fi
wait_owned "$observer_pid" 8 "$run/observer.exit"
observer_pid=
# All post-result collectors have ended before any recovery movement.
mkdir "$run/recovery"
setsid "$search_bin" --ros-args -p use_sim_time:=true -p mission_mode:=smoke \
 -p source_identity:="$identity" -p mission_output:="$run/recovery/mission.json" \
 -p min_confidence:=0.5 -p log_measurements:=true -p smoke_waypoints:=1 \
 -p smoke_start_index:="$index" > "$run/recovery/mission.log" 2>&1 &
mission_pid=$!;printf '%s\n' "$mission_pid" > "$run/recovery/mission.pid"
ruby "$helper" process "$mission_pid" "$run/recovery/mission-process.json"
# Bound orchestration only; production still uses its declared default limits.
wait_owned "$mission_pid" 480 "$run/recovery/mission.exit"
mission_pid=
set +e
ruby "$helper" assess "$run" > "$run/assessment.log" 2>&1
assessment_rc=$?
printf '%s\n' "$assessment_rc" > "$run/assessment.exit"
set -e
clean_exit=true
printf 'Candidate evidence retained at %s; assessment exit %s. No acceptance record written.\n' "$run" "$assessment_rc"
exit "$assessment_rc"
