#!/usr/bin/env bash
# Separate whole-dynamic-chain STARTUP diagnostic; not historical-TF evidence.
set -euo pipefail
[[ $# == 3 && $1 == --acknowledge-gazebo-validation ]] || { echo 'Usage: F4-missing-chain.sh --acknowledge-gazebo-validation NEW_DIR PERSISTENT_DETECTOR_DIR' >&2;exit 2; }
run=$2;detector_dir=$3
[[ ! -e "$run" ]] || { echo 'Refusing existing evidence' >&2;exit 2; }
mkdir -m 700 -p "$run";run=$(realpath "$run");detector_dir=$(realpath "$detector_dir")
fault_cases_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$fault_cases_dir/common.bash"
base=$fault_cases_dir
helper=$base/helpers.rb
probe=${validation_tools}/environment_history_probe
exec 9>/tmp/cse180-project-mission.lock
flock -n 9
if pgrep -f '[l]ib/search/search' > "$run/existing-search.txt";then echo 'Existing search: do not compete' >&2;exit 2;fi
identity=$(ruby "$CSE180_PROJECT_ROOT/scripts/acceptance-results.rb" --identity)
rg -q -F "$identity" "$CSE180_WS/build/search/source_identity.cpp"
[[ "$identity" == "$(cat "$detector_dir/source-context.txt")" ]]
detector_pid=$(cat "$detector_dir/detector.pid")
ruby "$helper" verify-process "$detector_pid" "$detector_dir/detector-process.json" detector
ruby -rjson - "$run/manifest.json" "$identity" <<'RUBY'
File.open(ARGV[0],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate({kind:'missing_entire_dynamic_chain_startup_only',source_identity:ARGV[1],mode:'smoke',waypoints:1,readiness_wall_timeout_sec:12.0,search_only_tf_remap:'/validation/f4_no_dynamic_tf',static_tf_unchanged:true,historical_only_case:false,acceptance_PASS_claimed:false})}
RUBY
capture_amcl_profile "$run"
sha256sum "${BASH_SOURCE[0]}" "$fault_cases_dir/common.bash" "$helper" "$probe" "$CSE180_WS/install/search/lib/search/search" > "$run/input-sha256.txt"
search_pid=;probe_pid=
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
wait_owned(){ local pid=$1 seconds=$2 output=$3 began=$SECONDS;while alive "$pid"&&((SECONDS-began<seconds));do sleep 0.1;done;if alive "$pid";then echo unverified_timeout > "$output";return 1;fi;local rc;if wait "$pid";then rc=0;else rc=$?;fi;printf '%s\n' "$rc" > "$output"; }
cleanup(){ local rc=$?;trap - EXIT INT TERM;set +e;if alive "$search_pid";then kill -INT "$search_pid";wait_owned "$search_pid" 10 "$run/abort-search.exit";fi;if alive "$probe_pid";then kill -TERM "$probe_pid";wait_owned "$probe_pid" 8 "$run/abort-probe.exit";fi;exit "$rc"; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid "$probe" --ros-args -r __node:=f4_missing_chain_probe -r /tf:=/validation/f4_no_dynamic_tf \
 -p use_sim_time:=true -p start_type_description_service:=false -p duration_wall_sec:=60.0 \
 -p require_motion:=false -p warmup_sim_sec:=0.0 -p source_identity:="$identity" \
 -p output_path:="$run/history.json" > "$run/history.log" 2>&1 &
probe_pid=$!
setsid "$CSE180_WS/install/search/lib/search/search" --ros-args -p use_sim_time:=true \
 -p mission_mode:=smoke -p smoke_waypoints:=1 -p readiness_wall_timeout_sec:=12.0 \
 -p min_confidence:=0.5 -p log_measurements:=true -p source_identity:="$identity" \
 -p mission_output:="$run/mission.json" -r /tf:=/validation/f4_no_dynamic_tf \
 > "$run/search.log" 2>&1 &
search_pid=$!;printf '%s\n' "$search_pid" > "$run/search.pid"
ruby "$helper" wait mission-result "$run" 30 "$run/terminal-observed.json"
wait_owned "$search_pid" 10 "$run/search.exit";search_pid=
if alive "$probe_pid";then kill -TERM "$probe_pid";fi
wait_owned "$probe_pid" 8 "$run/history.exit";probe_pid=
ruby -rjson -rdigest - "$run" <<'RUBY'
dir=ARGV[0];m=JSON.parse(File.read(File.join(dir,'mission.json')));h=JSON.parse(File.read(File.join(dir,'history.json')));events=File.readlines(File.join(dir,'mission.json.events.jsonl')).map{|l|JSON.parse(l)}
checks={explicit_readiness_failure:m['status']=='failed'&&m['reason'].start_with?('readiness_timeout_'),no_home_recorded:m['home_recorded']==false,no_actual_action_started:events.none?{|r|r['event']=='action_started'}&&m.fetch('actions').empty?,zero_view_credit:m['views_completed']==0,mission_reported_stopped_cleanup:m['stopped']&&m.fetch('cleanup').values.all?,static_mount_received:h.dig('tf_chain','base_link_from_oakd_rgb_camera_optical_frame','available')==true,dynamic_chain_unavailable:h.dig('tf_chain','map_from_odom','available')==false&&h.dig('tf_chain','odom_from_base_link','available')==false,partial_collector_kept_nonpassing:h['interrupted']==true&&h['collection_completed']==false&&h['pass']==false}
File.open(File.join(dir,'startup-assessment.json'),File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate({kind:'startup_only_candidate_review',checks:checks,status:checks.values.all? ? 'READY_FOR_ROOT_REVIEW':'INCOMPLETE_OR_CONTRADICTED',historical_tf_case_exercised:false,acceptance_PASS_claimed:false,raw_evidence:%w[mission.json mission.json.events.jsonl history.json].map{|n|p=File.join(dir,n);{path:p,sha256:Digest::SHA256.file(p).hexdigest}},limitations:['No independent selected-action cancellation is implied because no action was started.','A source-history partial capture is not an overall contract PASS.','This missing-chain startup case cannot replace the positive historical-TF case.']})}
exit(checks.values.all? ? 0:1)
RUBY
