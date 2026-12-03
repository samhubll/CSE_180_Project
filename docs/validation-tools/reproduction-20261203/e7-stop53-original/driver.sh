#!/usr/bin/env bash
set -eo pipefail
bundle=/tmp/cse180-e7-stop53-current-d4-run-20261203
project=/MRTP/CSE180/src/CSE_180_Project
run=${1:?new owned run}
source /tmp/cse180-validation/runtime-env.bash
cd "$project"
parent=$(cat /tmp/cse180-e7-long-view-depth10-9df-prep-20261203/parent-source-identity.txt)
variant=$(cat /tmp/cse180-e7-long-view-depth10-9df-prep-20261203/variant-source-identity.txt)
printf '%s\n' "$parent" > "$run/source-identity.txt"
printf '%s\n' "$variant" > "$run/variant-source-identity.txt"
cp "$bundle/bag-qos.yaml" "$run/bag-qos.yaml"
ruby "$bundle/preflight.rb" "$run"
bash "$bundle/profile-preflight.sh" "$run"
pids=(); names=(); cleaned=false; hold_pid=
save() { local name=$1 pid=$2; pids+=("$pid"); names+=("$name"); printf '%s\n' "$pid" > "$run/$name.pid"; ruby - "$pid" "$run/$name.token.json" <<'RUBY'
require 'json';p=ARGV[0];x=File.read('/proc/'+p+'/stat').split(') ',2).last.split;File.write(ARGV[1],JSON.generate({pid:p.to_i,start_ticks:x[19]})+"\n")
RUBY
}
signal_owned() { ruby "$bundle/signal-owned.rb" "$run/$1.token.json" "$2"; }
finish_child() {
 local name=$1 pid=$2 signal=$3 limit=$4 rc=0
 [[ -f "$run/$name.exit" ]] && return 0
 if ! ruby "$bundle/process.rb" wait "$run/$name.token.json" "$limit";then signal_owned "$name" "$signal" || true;fi
 if ! ruby "$bundle/process.rb" wait "$run/$name.token.json" 30;then printf '124\n' > "$run/$name.exit";echo "$name remains alive; root intervention" >> "$run/NEEDS_ROOT_INTERVENTION.txt";return 1;fi
 wait "$pid" || rc=$?
 printf '%s\n' "$rc" > "$run/$name.exit"
}
cleanup() {
 local original=$?;trap - EXIT INT TERM
 if [[ $cleaned != true ]]; then
  if [[ -n $hold_pid ]] && signal_owned hold 0; then
   timeout --signal=TERM --kill-after=2 12 /tmp/cse180-validation-tools/cancel_mission --ros-args \
    -p use_sim_time:=true -p acknowledge_validation:=true -p source_identity:="$variant" \
    -p wall_timeout_sec:=10.0 -p output_path:="$run/emergency-cancel.json" > "$run/emergency-cancel.log" 2>&1 || true
   finish_child hold "$hold_pid" TERM 35 || true
  fi
  for ((i=0;i<${#pids[@]};i++)); do signal_owned "${names[$i]}" INT || true; done
  for ((i=0;i<${#pids[@]};i++)); do finish_child "${names[$i]}" "${pids[$i]}" TERM 5 || true; done
 fi
 printf '%s\n' "$original" > "$run/driver.exit"
 exit "$original"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid ros2 bag record --use-sim-time --node-name e7_stop53_depth10_raw_recorder --disable-keyboard-controls \
 --storage sqlite3 --compression-mode file --compression-format zstd --compression-threads 1 --compression-queue-size 2 \
 --qos-profile-overrides-path "$run/bag-qos.yaml" --max-bag-size 1073741824 --max-bag-duration 900 --max-cache-size 16777216 \
 --output "$run/raw-bag" --topics /clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel \
 /search/mission_status /people/detections /people/markers /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info \
 > "$run/recorder.log" 2>&1 & bag_pid=$!;save recorder "$bag_pid"
ruby "$bundle/wait-ready.rb" "$run/recorder.log" 60 bag "$run/recorder.token.json"
setsid /tmp/cse180-native-capture-v2-20261202/build/native_pose_capture --ros-args \
 -p use_sim_time:=true -p acknowledge_gazebo_validation:=true -p source_identity:="$variant" \
 -p output_path:="$run/native-poses.jsonl" -p metadata_path:="$run/native-poses.meta.json" \
 -p mission_result_path:="$run/hold.json" -p duration_wall_sec:=1800.0 > "$run/native.log" 2>&1 & native_pid=$!;save native "$native_pid"
ruby "$bundle/wait-ready.rb" "$run/native.log" 45 native "$run/native.token.json"
setsid /tmp/cse180-camera-reliable-v5-20261202/build/source_image_capture --ros-args \
 -p use_sim_time:=true -p acknowledge_validation:=true -p source_identity:="$variant" \
 -p capture_empty_arrays:=true -p warmup_sim_sec:=7.0 -p duration_wall_sec:=1800.0 \
 -p maximum_images:=5000 -p maximum_capture_bytes:=1073741824 \
 -p mission_result_path:="$run/hold.json" -p output_directory:="$run/camera" > "$run/camera.log" 2>&1 & camera_pid=$!;save camera "$camera_pid"
ruby "$bundle/wait-ready.rb" "$run/camera.log" 90 camera "$run/camera.token.json" "$run/camera/frames.jsonl"
setsid /tmp/cse180-history-source-safety-v2/build/environment_history_probe --ros-args \
 -r __node:=e7_stop53_depth10_source_history -p use_sim_time:=true -p duration_wall_sec:=180.0 \
 -p warmup_sim_sec:=7.0 -p require_motion:=true -p source_identity:="$variant" \
 -p output_path:="$run/source-safety-v2.json" > "$run/source-safety-v2.log" 2>&1 & history_pid=$!;save source-safety-v2 "$history_pid"
[[ "$parent" == "$(ruby scripts/acceptance-results.rb --identity)" ]]
for recorder_name in recorder native camera; do signal_owned "$recorder_name" 0 || exit 124;done
setsid flock -n -F /tmp/cse180-project-mission.lock /tmp/cse180-e7-long-view-depth10-9df-prep-20261203/build/e7_long_view --ros-args \
 -p use_sim_time:=true -p mission_mode:=smoke -p acknowledge_e7_long_view_validation:=true \
 -p source_identity:="$variant" -p smoke_waypoints:=1 -p smoke_start_index:=52 \
 -p view_wall_timeout_sec:=60.0 -p max_depth_m:=10.0 -p min_confidence:=0.5 -p log_measurements:=true \
 -p mission_output:="$run/hold.json" > "$run/hold.log" 2>&1 & hold_pid=$!;save hold "$hold_pid"
# Actual private-node runtime depth/threshold/source binding before capture assessment.
timeout --signal=TERM --kill-after=2 20 ros2 param dump /search > "$run/search-parameters.yaml" 2> "$run/search-parameters.stderr"
ruby -ryaml - "$run/search-parameters.yaml" "$variant" <<'DEPTH10'
p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
e={'use_sim_time'=>true,'mission_mode'=>'smoke','source_identity'=>ARGV[1],'smoke_waypoints'=>1,'smoke_start_index'=>52,'max_depth_m'=>10.0,'min_confidence'=>0.5}
raise 'Actual private depth10/source/route settings wrong' unless e.all?{|k,v|p[k]==v}
DEPTH10
retiring_hold=false
while signal_owned hold 0; do
 for recorder_name in recorder native camera; do
  if ! signal_owned "$recorder_name" 0; then
   case "$recorder_name" in native) ended_pid=$native_pid;; camera) ended_pid=$camera_pid;; recorder) ended_pid=$bag_pid;; esac
   set +e;wait "$ended_pid";capture_rc=$?;set -e
   printf '%s\n' "$capture_rc" > "$run/$recorder_name.exit"
   if ! ruby "$bundle/terminal-capture.rb" "$run" "$recorder_name" "$capture_rc" > "$run/terminal-capture-$recorder_name.json" 2> "$run/terminal-capture-$recorder_name.stderr"; then
    printf 'Critical recorder exited without a matching completed current hold/capture witness\n' >&2;exit 124
   fi
   # Terminal-aware capture legitimately completed. The same hold must retire
   # within35 real seconds; stopped odometry/restoration checks still follow.
   if ! ruby "$bundle/process.rb" wait "$run/hold.token.json" 35; then
    printf 'Hold did not retire after matching terminal capture\n' >&2;exit 124
   fi
   retiring_hold=true;break
  fi
 done
 [[ $retiring_hold == true ]] && break
 sleep 1
done
set +e;wait "$hold_pid";hold_rc=$?;set -e;printf '%s\n' "$hold_rc" > "$run/hold.exit"
setsid /tmp/cse180-validation-tools/odom_capture --ros-args -p use_sim_time:=true -p source_identity:="$variant" \
 -p output_path:="$run/stopped-odom.json" -p duration_wall_sec:=10.0 > "$run/stopped-odom.log" 2>&1 & stop_pid=$!;save stopped-odom "$stop_pid"
finish_child stopped-odom "$stop_pid" INT 35
sleep 5
signal_owned recorder INT || true
finish_child recorder "$bag_pid" TERM 90
finish_child native "$native_pid" INT 35
finish_child camera "$camera_pid" INT 35
# Bounded180wall representative cohort may finish before the entire hold.
finish_child source-safety-v2 "$history_pid" TERM 190
timeout --signal=TERM --kill-after=3 45 ros2 param dump /controller_server > "$run/controller-after.yaml" 2> "$run/controller-after.stderr"
ruby "$bundle/check-closed.rb" "$run";assessment_rc=$?
cleaned=true
exit "$assessment_rc"
