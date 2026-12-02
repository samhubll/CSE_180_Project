#!/usr/bin/env bash
# Copyright 2026 CSE180 student
# SPDX-License-Identifier: Apache-2.0
# Offline validated candidate; live case remains UNRUN until root executes it.
set -euo pipefail
[[ $# == 8 && $1 == --acknowledge-visible-positive-gazebo-case ]] || {
 echo 'Usage: run-case.sh --acknowledge-visible-positive-gazebo-case NEW_DIR DETECTOR_OWNER COMPILED_ROUTE_INDEX GUARDED_BINARY OBSERVER_BINARY CANCEL_BINARY HISTORY_BINARY' >&2;exit 2;
}
run=$2; detector_dir=$3; index=$4; guarded=$5
observer=$6; cancel=$7; history=$8
draft=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$draft/../../.." && pwd)
[[ ! -e "$run" && $index =~ ^[0-9]+$ && -x "$guarded" &&
   -x "$observer" && -x "$cancel" && -x "$history" ]] || exit 2
# Legacy tf_epoch_fault MUST NOT silently ignore new ROS parameter overrides.
rg -a -q 'confirmed_prerequisite_guard_v1' "$guarded" || {
 echo 'REFUSED: unguarded relay cannot enforce confirmed-track/home prerequisite' >&2;exit 2;
}
# ROS/colcon setup references optional unset variables.
set +u
source "$repo/scripts/ros-env.bash"
set -u
mkdir -m 700 -p "$run";run=$(realpath "$run");detector_dir=$(realpath "$detector_dir")
helper=$repo/docs/validation-tools/fault-cases/helpers.rb
search=$CSE180_WS/install/search/lib/search/search
exec 9>/tmp/cse180-project-mission.lock
flock -n 9 || exit 2
pgrep -f '[l]ib/search/search' > "$run/existing-search.txt" && exit 2
if ! ruby -rjson - "$run/existing-relays.json" <<'RUBY'
rows=Dir.glob('/proc/[0-9]*/cmdline').filter_map do |path|
 begin
  argv=File.binread(path).split("\0");name=File.basename(argv.first.to_s)
  next unless %w[tf_epoch_fault tf_epoch_fault_guarded relay].include?(name)
  {pid:path.split('/')[2].to_i,argv:argv}
 rescue Errno::ENOENT;nil;end
end
File.open(ARGV[0],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(rows)}
exit(rows.empty? ? 0:1)
RUBY
then exit 2;fi
identity=$(ruby "$repo/scripts/acceptance-results.rb" --identity)
[[ "$identity" == "$(cat "$detector_dir/source-context.txt")" ]]
rg -q -F "$identity" "$CSE180_WS/build/search/source_identity.cpp"
detector_pid=$(cat "$detector_dir/detector.pid")
ruby "$helper" verify-process "$detector_pid" "$detector_dir/detector-process.json" detector
"$guarded" --capabilities > "$run/guard-capability.json"
ruby -rjson -rdigest - "$run/guard-capability.json" "$draft/tf_epoch_fault_guarded.cpp" <<'RUBY'
j=JSON.parse(File.read(ARGV[0]));abort 'Guard capability/source mismatch' unless j['guard']=='confirmed_prerequisite_guard_v1'&&j['ROS_initialized']==false&&j['source_sha256']==Digest::SHA256.file(ARGV[1]).hexdigest
RUBY
ruby -rjson -rtime - "$run/protocol.json" "$identity" "$index" <<'RUBY'
row={kind:'UNRUN_candidate_declared_before_execution',source_identity:ARGV[1],utc:Time.now.utc.iso8601(6),smoke_start_index:ARGV[2].to_i,smoke_waypoints:1,visible_person_supplied_by_root:true,injection_requires_actual_home_and_two_source_confirmed_person_and_matching_fresh_marker:true,expected_selected_action:'navigate',expected_terminal:'succeeded',expected_mission_status:'failed',offset_m:0.8,window_wall_sec:2,fixture_deadline_wall_sec:180,full_B3_or_person_accuracy_claim:false,acceptance_PASS_claimed:false}
File.open(ARGV[0],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(row)}
RUBY
sha256sum "${BASH_SOURCE[0]}" "$guarded" "$observer" "$cancel" "$history" "$search" "$draft"/*.rb "$draft"/*.sh "$draft"/*.cpp > "$run/input-sha256.txt"
mission_pid=;observer_pid=;fixture_pid=;history_pid=;recorder_pid=;guard_pid=;normal_end=false
declare -A owned_tokens=()
proc_identity(){
 local pid=$1 row rest;[[ $pid =~ ^[1-9][0-9]*$ && -r /proc/$pid/stat ]]||return 1
 IFS= read -r row < "/proc/$pid/stat"||return 1;rest=${row##*) }
 local -a fields;read -r -a fields <<< "$rest";[[ ${#fields[@]} -ge 20 ]]||return 1
 actual_start=${fields[19]};actual_state=${fields[0]}
}
remember_owned(){
 local pid=$1;proc_identity "$pid"||return 1;owned_tokens[$pid]=$actual_start
 ruby "$helper" process "$pid" "$run/owned-process-$pid.json"
}
alive(){
 local pid=${1:-};[[ -n $pid && -n ${owned_tokens[$pid]:-} ]]||return 1
 proc_identity "$pid"||return 1
 [[ $actual_start == "${owned_tokens[$pid]}" && $actual_state != Z ]]
}
wait_owned(){ local pid=$1 seconds=$2 output=$3 began=$SECONDS;while alive "$pid"&&((SECONDS-began<seconds));do sleep .1;done;if alive "$pid";then echo unverified_timeout > "$output";return 1;fi;local rc;if wait "$pid";then rc=0;else rc=$?;fi;printf '%s\n' "$rc" > "$output"; }
stop_owned(){ local pid=$1 signal=$2 seconds=$3 output=$4;if alive "$pid";then kill "-$signal" "$pid";fi;wait_owned "$pid" "$seconds" "$output"; }
cleanup(){
 local rc=$?;trap - EXIT;trap '' INT TERM;set +e
 # Global TF/world/detector were never modified. Only owned test processes stop.
 if alive "$mission_pid";then
  "$cancel" --ros-args -p use_sim_time:=true -p acknowledge_validation:=true -p source_identity:="$identity" -p wall_timeout_sec:=5.0 -p output_path:="$run/emergency-cancel.json" > "$run/emergency-cancel.log" 2>&1
  stop_owned "$mission_pid" INT 15 "$run/abort-search.exit"
  alive "$mission_pid"&&echo "Owned search PID $mission_pid remains; inspect real Nav2 goals" > "$run/NEEDS_ROOT_INTERVENTION.txt"
 fi
 for item in fixture history guard;do case "$item" in fixture)pid=$fixture_pid;;history)pid=$history_pid;;guard)pid=$guard_pid;;esac
  alive "$pid"&&stop_owned "$pid" TERM 8 "$run/abort-$item.exit"
 done
 alive "$observer_pid"&&stop_owned "$observer_pid" TERM 8 "$run/abort-observer.exit"
 alive "$recorder_pid"&&stop_owned "$recorder_pid" TERM 20 "$run/abort-recorder.exit"
 [[ "$normal_end" == true ]]||echo 'Candidate incomplete; no acceptance claim' > "$run/ORCHESTRATION_INCOMPLETE.txt"
 exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
cat > "$run/bag-qos.yaml" <<'YAML'
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
/people/markers:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
YAML
setsid ros2 bag record --use-sim-time --node-name epoch_raw_recorder --disable-keyboard-controls --storage sqlite3 --qos-profile-overrides-path "$run/bag-qos.yaml" --output "$run/raw-bag" --topics /clock /tf /validation/epoch_tf /tf_static /odom /cmd_vel /amcl_pose /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info /people/detections /people/markers /search/mission_status /search/mission_result > "$run/recorder.log" 2>&1 &
recorder_pid=$!;remember_owned "$recorder_pid"
ruby - "$run/recorder.log" <<'RUBY'
deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+45
loop do
 text=File.read(ARGV[0]);break if text.include?("Subscribed to topic '/people/detections'")&&text.include?("Subscribed to topic '/tf'")
 abort 'Recorder not armed' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline;sleep 0.05
end
RUBY
setsid "$observer" --ros-args -r __node:=epoch_stop_observer -p use_sim_time:=true -p source_identity:="$identity" -p expected_action:=navigate -p expected_terminal:=succeeded -p expected_mission_status:=failed -p duration_wall_sec:=360.0 -p minimum_zero_sim_sec:=3.0 -p output_path:="$run/observer.json" > "$run/observer.log" 2>&1 &
observer_pid=$!;remember_owned "$observer_pid"
ruby "$helper" wait observer-clock "$run" 15 "$run/observer-armed.json"
# Events/log paths MUST still be absent when the guarded fixture starts.
setsid "$guarded" --ros-args -p use_sim_time:=true -p acknowledge_validation:=true -p source_identity:="$identity" -p duration_wall_sec:=180.0 -p output_path:="$run/fixture.json" -p mission_events_path:="$run/mission.json.events.jsonl" -p search_log_path:="$run/mission.log" > "$run/fixture.log" 2>&1 &
fixture_pid=$!;remember_owned "$fixture_pid"
ruby - "$run/fixture.log" <<'RUBY'
deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+10
loop do
 break if File.read(ARGV[0]).include?('Relaying /tf to /validation/epoch_tf')
 abort 'Fixture did not validate new paths/start' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline;sleep 0.05
end
RUBY
setsid "$history" --ros-args -r __node:=epoch_source_history -p use_sim_time:=true -p source_identity:="$identity" -p duration_wall_sec:=360.0 -p warmup_sim_sec:=0.5 -p output_path:="$run/history.json" -r /tf:=/validation/epoch_tf > "$run/history.log" 2>&1 &
history_pid=$!;remember_owned "$history_pid"
setsid "$search" --ros-args -p use_sim_time:=true -p mission_mode:=smoke -p smoke_waypoints:=1 -p smoke_start_index:="$index" -p source_identity:="$identity" -p mission_output:="$run/mission.json" -p min_confidence:=0.5 -p log_measurements:=true -r /tf:=/validation/epoch_tf > "$run/mission.log" 2>&1 &
mission_pid=$!;remember_owned "$mission_pid"
ruby "$helper" process "$mission_pid" "$run/mission-process.json"
ruby "$helper" wait mission-result "$run" 210 "$run/terminal-observed.json"
wait_owned "$mission_pid" 15 "$run/mission.exit";mission_pid=
wait_owned "$fixture_pid" 25 "$run/fixture.exit";fixture_pid=
stop_owned "$history_pid" TERM 8 "$run/history.exit";history_pid=
# Fresh independent stopped proof, never a passing action claim from this guard.
zero=false
for seconds in 10 30;do
 setsid "$observer" --ros-args -r __node:=epoch_post_result_guard -p use_sim_time:=true -p source_identity:="$identity" -p expected_action:=navigate -p expected_terminal:=succeeded -p expected_mission_status:=failed -p duration_wall_sec:="$seconds.0" -p minimum_zero_sim_sec:=3.0 -p output_path:="$run/zero-guard-$seconds.json" > "$run/zero-guard-$seconds.log" 2>&1 &
 guard_pid=$!;remember_owned "$guard_pid";wait_owned "$guard_pid" "$((seconds+8))" "$run/zero-guard-$seconds.exit";guard_pid=
 if ruby "$helper" zero-guard "$run/mission.json" "$run/zero-guard-$seconds.json" "$run/zero-proof-$seconds.json";then zero=true;break;fi
done
[[ "$zero" == true ]]||exit 1
stop_owned "$observer_pid" INT 8 "$run/observer.exit";observer_pid=
stop_owned "$recorder_pid" TERM 20 "$run/recorder.exit";recorder_pid=
[[ -s "$run/raw-bag/metadata.yaml" ]]||exit 1
[[ "$(cat "$run/recorder.exit")" == 0 ]]||exit 1
# Restore by using the untouched global /tf, no remap and no fixture publisher.
mkdir "$run/recovery"
setsid "$search" --ros-args -p use_sim_time:=true -p mission_mode:=smoke -p smoke_waypoints:=1 -p smoke_start_index:="$index" -p source_identity:="$identity" -p mission_output:="$run/recovery/mission.json" -p min_confidence:=0.5 -p log_measurements:=true > "$run/recovery/mission.log" 2>&1 &
mission_pid=$!;remember_owned "$mission_pid";wait_owned "$mission_pid" 480 "$run/recovery/mission.exit";mission_pid=
ruby "$draft/assess.rb" "$run"
normal_end=true
