#!/usr/bin/env bash
# Prepared candidate only; root supplies a stationary, genuinely visible person.
set -euo pipefail
[[ $# == 3 && $1 == --acknowledge-stationary-visible-person ]] || { echo 'Usage: F4-historical.sh --acknowledge-stationary-visible-person NEW_DIR PERSISTENT_DETECTOR_DIR' >&2;exit 2; }
run=$2;detector_dir=$3
[[ ! -e "$run" ]] || { echo 'Refusing existing evidence' >&2;exit 2; }
mkdir -m 700 -p -- "$run";run=$(realpath "$run");detector_dir=$(realpath "$detector_dir")
fault_cases_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$fault_cases_dir/common.bash"
base=$fault_cases_dir
helper=$base/helpers.rb
inspect=$base/F4-inspect.rb
probe=${validation_tools}/environment_history_probe
relay=/opt/ros/jazzy/lib/topic_tools/relay
search_bin=$CSE180_WS/install/search/lib/search/search
for executable in "$probe" "$relay" "$search_bin";do [[ -x "$executable" ]] || { echo "Missing C++ executable: $executable" >&2;exit 2; };done
[[ -f /opt/ros/jazzy/lib/librosbag2_storage_sqlite3.so ]] || { echo 'Missing native SQLite rosbag storage' >&2;exit 2; }
exec 9>/tmp/cse180-project-mission.lock
flock -n 9 || { echo 'Another mission owns the simulator' >&2;exit 2; }
if pgrep -f '[l]ib/search/search' > "$run/existing-search.txt";then echo 'Existing search: do not compete' >&2;exit 2;fi
if pgrep -f '[t]opic_tools/relay([[:space:]]|$)' > "$run/existing-relays.txt";then echo 'Existing relay: investigate before this isolated TF test' >&2;exit 2;fi
identity=$(ruby "$CSE180_PROJECT_ROOT/scripts/acceptance-results.rb" --identity)
rg -q -F "$identity" "$CSE180_WS/build/search/source_identity.cpp"
[[ "$identity" == "$(cat "$detector_dir/source-context.txt")" ]] || { echo 'Persistent detector identity differs' >&2;exit 2; }
detector_pid=$(cat "$detector_dir/detector.pid")
ruby "$helper" verify-process "$detector_pid" "$detector_dir/detector-process.json" detector
ruby "$helper" process "$detector_pid" "$run/detector-process.json"
ruby -rjson -rtime - "$run/manifest.json" "$identity" <<'RUBY'
row={schema_version:1,kind:'predeclared_historical_tf_candidate',source_identity:ARGV[1],utc:Time.now.utc.iso8601(6),stationary_visible_person_supplied_by_root:true,motion_goals_sent_by_runner:0,person_truth_used_by_runner:false,late_topic:'/validation/late_tf',source_topic:'/tf',static_topic:'/tf_static',search_mode:'perception',confidence_threshold:0.5,min_confidence:0.5,prephase_positive_performance_sources_required:6,prephase_positive_matched_arrays_required:2,collector_warmup_sim_sec:0.0,collector_duration_wall_sec:360.0,fresh_confirmation_wall_timeout_sec:45.0,relay_output_qos:{reliability:'reliable',durability:'volatile',history:'keep_last',depth:100},acceptance_PASS_claimed:false}
File.open(ARGV[0],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(row)}
RUBY
capture_amcl_profile "$run"
sha256sum "$helper" "$fault_cases_dir/common.bash" "$inspect" "${BASH_SOURCE[0]}" "$probe" "$relay" /opt/ros/jazzy/lib/librelay_node.so "$search_bin" /opt/ros/jazzy/share/topic_tools/package.xml > "$run/input-sha256.txt"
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
  depth: 1
YAML
search_pid=;relay_pid=;pre_pid=;history_pid=;bag_pid=;clean_exit=false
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
wait_owned(){ local pid=$1 seconds=$2 output=$3 began=$SECONDS;while alive "$pid"&&((SECONDS-began<seconds));do sleep 0.1;done;if alive "$pid";then printf 'unverified_timeout\n' > "$output";return 1;fi;local rc;if wait "$pid";then rc=0;else rc=$?;fi;printf '%s\n' "$rc" > "$output"; }
stop_owned(){ local pid=$1 sig=$2 seconds=$3 output=$4;if alive "$pid";then kill "-$sig" "$pid" 2>/dev/null || true;fi;wait_owned "$pid" "$seconds" "$output"; }
record(){ ruby "$helper" record "$run/timeline.jsonl" "$1"; }
stop_recorder(){
 local phase=$1
 record "${phase}_recorder_SIGTERM_command"
 if ! stop_owned "$bag_pid" TERM 20 "$run/${phase}-recorder.exit"; then
  printf 'Owned recorder did not exit within 20 wall seconds after SIGTERM; inspect PID %s.\n' "$bag_pid" \
   >> "$run/NEEDS_ROOT_INTERVENTION.txt"
 fi
 ruby -rjson -rdigest - "$run" "$phase" "$bag_pid" <<'RUBY'
directory,phase,pid=ARGV
exit_path=File.join(directory,"#{phase}-recorder.exit")
metadata=File.join(directory,'raw-bag','metadata.yaml')
exit_value=File.file?(exit_path) ? File.read(exit_path).strip : 'missing'
written=File.file?(metadata)&&File.size(metadata)>0
observed=exit_value=='0'&&written
row={kind:'actual_owned_recorder_shutdown',signal:'SIGTERM',pid:Integer(pid),
  exit_status:exit_value,metadata_written:written,
  metadata_sha256:written ? Digest::SHA256.file(metadata).hexdigest : nil,
  graceful_shutdown_observed:observed,acceptance_PASS_claimed:false,
  scope:'Exit and metadata evidence only; raw-message inspection remains separate.'}
File.open(File.join(directory,"#{phase}-recorder-shutdown.json"),File::WRONLY|File::CREAT|File::EXCL,0600) do |file|
  file.puts JSON.pretty_generate(row)
end
exit(observed ? 0 : 1)
RUBY
}
cleanup(){
 local rc=$?;trap - EXIT INT TERM;set +e
 [[ -n "$search_pid" ]]&&stop_owned "$search_pid" INT 10 "$run/abort-search.exit" || true
 [[ -n "$relay_pid" ]]&&stop_owned "$relay_pid" TERM 8 "$run/abort-relay.exit" || true
 [[ -n "$pre_pid" ]]&&stop_owned "$pre_pid" TERM 8 "$run/abort-prephase.exit" || true
 [[ -n "$history_pid" ]]&&stop_owned "$history_pid" TERM 8 "$run/abort-history.exit" || true
 [[ -n "$bag_pid" ]]&&stop_recorder abort || true
 if [[ "$clean_exit" != true ]];then printf 'Incomplete candidate; no historical-TF acceptance claim. Exit %s\n' "$rc" > "$run/ORCHESTRATION_INCOMPLETE.txt";fi
 exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# ros2 bag's installed CLI delegates recording/subscriptions to native C++
# rosbag2_transport::Recorder. No Python sensor collector is introduced.
setsid ros2 bag record --use-sim-time --node-name f4_raw_recorder \
 --disable-keyboard-controls --storage sqlite3 --qos-profile-overrides-path "$run/bag-qos.yaml" \
 --output "$run/raw-bag" --topics /clock /tf /validation/late_tf /tf_static \
 /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info \
 /people/detections /people/markers /odom /amcl_pose \
 > "$run/recorder.log" 2>&1 &
bag_pid=$!;printf '%s\n' "$bag_pid" > "$run/recorder.pid"
# Actual recorder discovery, not a blind sleep; a failure stays incomplete.
ruby - "$run/recorder.log" "$run/recorder-ready.json" <<'RUBY'
require 'json';deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+45
loop do
 text=File.file?(ARGV[0]) ? File.read(ARGV[0]):''
 if text.include?('Listening for topics...')&&text.include?("Subscribed to topic '/people/detections'")
  File.open(ARGV[1],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate({observed:true,condition:'native recorder listening and subscribed to actual detections'})};exit 0
 end
 abort 'Recorder did not observe detector within45wallseconds' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline
 sleep 0.05
end
RUBY
setsid "$probe" --ros-args -r __node:=f4_history_probe -r /tf:=/validation/late_tf \
 -p use_sim_time:=true -p start_type_description_service:=false \
 -p duration_wall_sec:=360.0 -p require_motion:=false -p warmup_sim_sec:=0.0 \
 -p source_identity:="$identity" -p output_path:="$run/history.json" > "$run/history.log" 2>&1 &
history_pid=$!;printf '%s\n' "$history_pid" > "$run/history.pid"
setsid "$probe" --ros-args -r __node:=f4_prephase_probe -r /tf:=/validation/late_tf \
 -p use_sim_time:=true -p start_type_description_service:=false \
 -p duration_wall_sec:=360.0 -p require_motion:=false -p warmup_sim_sec:=0.0 \
 -p source_identity:="$identity" -p output_path:="$run/prephase.json" > "$run/prephase.log" 2>&1 &
pre_pid=$!;printf '%s\n' "$pre_pid" > "$run/prephase.pid"
setsid "$search_bin" --ros-args -p use_sim_time:=true -p mission_mode:=perception \
 -p source_identity:="$identity" -p min_confidence:=0.5 -p log_measurements:=true \
 -r /tf:=/validation/late_tf > "$run/search.log" 2>&1 &
search_pid=$!;printf '%s\n' "$search_pid" > "$run/search.pid"
ruby "$helper" process "$search_pid" "$run/search-process.json"
offset=$(wc -c < "$detector_dir/detector.log")
ruby "$inspect" wait-performance "$detector_dir/detector.log" "$offset" 6 "$run/actual-positive-performance.json"
record prephase_terminated_after_actual_positives
# Deliberately avoid the normal extra one-second drain so pending genuine old
# sources can overlap arrival of new dynamic TF in the continuous collector.
stop_owned "$pre_pid" TERM 8 "$run/prephase.exit";pre_pid=
ruby "$inspect" prephase "$run/prephase.json" "$run/prephase-proof.json"
floor=$(ruby -rjson -e 'puts JSON.parse(File.read(ARGV[0])).fetch("latest_positive_source_ns")' "$run/prephase-proof.json")
record relay_start_command
setsid "$relay" --ros-args -r __node:=late_tf_relay \
 -p use_sim_time:=true -p input_topic:=/tf -p output_topic:=/validation/late_tf -p lazy:=false \
 -p qos_overrides./validation/late_tf.publisher.reliability:=reliable \
 -p qos_overrides./validation/late_tf.publisher.durability:=volatile \
 -p qos_overrides./validation/late_tf.publisher.history:=keep_last \
 -p qos_overrides./validation/late_tf.publisher.depth:=100 > "$run/relay.log" 2>&1 &
relay_pid=$!;printf '%s\n' "$relay_pid" > "$run/relay.pid"
ruby "$helper" process "$relay_pid" "$run/relay-process.json"
ruby "$inspect" wait-search-confirmation "$run/search.log" "$floor" "$run/later-confirmation.json"
record later_real_confirmation_observed
# Wait for actual source-tagged old positive rejections, not elapsed time alone.
ruby -rjson - "$run/prephase-proof.json" "$run/search.log" "$run/old-rejection-observed.json" <<'RUBY'
pre=JSON.parse(File.read(ARGV[0]));sources=pre.fetch('positive_matched_rejections').map{|r|r.fetch('source_ns')};deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+15
loop do
 rows=File.readlines(ARGV[1]).filter_map{|l|m=/Localization rejection source=(\d+)\.(\d{9}) reason=unavailable_image_time_tf/.match(l);m&&m[1].to_i*1000000000+m[2].to_i}.uniq
 matched=sources&rows
 if matched.size>=2;File.open(ARGV[2],File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate({observed:true,actual_old_positive_search_rejection_sources:matched})};exit 0;end
 abort 'No two actual old positive source rejections observed' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline
 sleep 0.05
end
RUBY
stop_owned "$history_pid" TERM 8 "$run/history.exit";history_pid=
stop_owned "$search_pid" INT 10 "$run/search.exit";search_pid=
stop_owned "$relay_pid" TERM 8 "$run/relay.exit";relay_pid=
record owned_search_and_relay_stopped
stop_recorder normal;bag_pid=
set +e
ruby "$inspect" bag "$run" > "$run/inspection.log" 2>&1
rc=$?;printf '%s\n' "$rc" > "$run/inspection.exit"
set -e
clean_exit=true
printf 'Historical TF candidate retained: %s (offline review exit%s; no acceptance record)\n' "$run" "$rc"
exit "$rc"
