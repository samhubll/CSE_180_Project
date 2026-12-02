#!/usr/bin/env bash
# Prospective owned Gazebo-only diagnostic. No world launch, translation or pose reset.
set -eo pipefail
usage() { echo 'Usage: run.sh --gazebo-two-spin PROJECT_ROOT OWNED_WAREHOUSE_RUN NEW_RUN DIAGNOSTIC_BIN VALIDATION_BIN CID [--alpha4-course-default]' >&2; }
if [[ ${1:-} == --help ]];then usage;exit 0;fi
[[ $# == 7 || $# == 8 ]] && [[ $1 == --gazebo-two-spin ]] || { usage;exit 2; }
repo=$(realpath -- "$2");world=$(realpath -- "$3");run=$4;diag=$(realpath -- "$5");validation=$(realpath -- "$6");identity=$7
profile_option=false
if [[ $# == 8 ]];then [[ $8 == --alpha4-course-default ]] || { usage;exit 2; };profile_option=true;fi
[[ $identity =~ ^[0-9a-f]{64}$ && ! -e $run ]] || { echo 'Require exact CID and new output directory' >&2;exit 2; }
worker=$diag/navigator_worker;cancel=$diag/cancel_backup;gate=$diag/stationary_gate
native=$validation/native_pose_capture;camera=$diag/source_image_capture_v5
for bin in "$worker" "$cancel" "$gate" "$native" "$camera";do [[ -x $bin ]] || { echo "Missing executable: $bin" >&2;exit 2; };done
# Match a live exact owned-session token and the recorded Gazebo launch command.
ruby - "$world" <<'OWNER'
r=ARGV.fetch(0);pid=Integer(File.read(r+'/owner.pid'));start=File.read(r+'/owner.start_ticks').strip
s=File.read('/proc/'+pid.to_s+'/stat').split(') ',2).last.split
raise 'Wrong/dead warehouse owner' unless s[19]==start&&!%w[Z X].include?(s[0])
uid=File.read('/proc/'+pid.to_s+'/status')[/^Uid:\s+(\d+)/,1].to_i;raise 'Warehouse owner UID differs' unless uid==Process.euid
cmd=File.read(r+'/command.txt');raise 'Expected tracked Gazebo warehouse launch' unless cmd.include?('ros2 launch search warehouse.launch.xml')&&cmd.include?('use_sim_time:=true')
OWNER
exec 9>/tmp/cse180-project-mission.lock
flock -n 9 || { echo 'Another project mission owns motion' >&2;exit 2; }
source "$repo/scripts/ros-env.bash"
set -u
[[ "$(ruby "$repo/scripts/acceptance-results.rb" --identity)" == "$identity" ]] || { echo 'Source identity mismatch' >&2;exit 2; }
pgrep -f '[l]ib/search/search|[e]7_long_view|[b]uild/navigator_worker|[v]alidation_motion' >/dev/null && { echo 'Existing motion process requires review' >&2;exit 2; }
mkdir -p -- "$(dirname -- "$run")"
mkdir -m 700 -- "$run";run=$(realpath -- "$run")
printf '%s\n' "$identity" > "$run/source-identity.txt"
printf '%s\n' "$$" > "$run/driver.pid"
ruby -rjson -rdigest - "$run" "$identity" "$profile_option" "$worker" "$cancel" "$gate" "$native" "$camera" <<'PROTOCOL'
r,cid,profile,*bins=ARGV
j={scope:'Prospective standalone Gazebo two-Spin diagnostic only; no mission/view/home success',source_identity:cid,use_sim_time:true,angles_rad:[Math::PI/2,-Math::PI/2],translation_dispatches:0,native_is_validation_only:true,alpha4_course_default_option:profile=='true',alpha4_original:0.001,alpha4_option:0.2,restore_required:profile=='true',capture_duration_wall_sec:180,stop_rule:'3sim <=.01m/s/<=.02rad/s; fresh sources;2no-motion ACKs separated by>=1sim;10sim stopped tail',tool_binaries:bins.map{|p|{path:p,sha256:Digest::SHA256.file(p).hexdigest}}}
File.write(r+'/protocol.json',JSON.pretty_generate(j)+"\n")
PROTOCOL
# A dump/readback comparison may query parameters; it never invents a pose.
parameter_check() {
 ruby -ryaml -rjson - "$@" <<'PARAMETERS'
mode=ARGV.shift
load_params=->(p){j=YAML.safe_load(File.read(p));d=j.fetch('/amcl').fetch('ros__parameters');raise 'AMCL must use sim time' unless d['use_sim_time']==true;d}
a=load_params.call(ARGV.shift);raise 'Expected original alpha4 .001' unless a.fetch('alpha4')==0.001
if mode=='before';puts JSON.generate(pass:true,alpha4:a['alpha4']);exit;end
raise 'Unknown parameter-check phase' unless %w[active restored unchanged].include?(mode)
b=load_params.call(ARGV.shift);wanted=mode=='active' ? 0.2 : a.fetch('alpha4');raise 'Alpha4 readback mismatch' unless b.fetch('alpha4')==wanted
raise 'Other AMCL parameter changed' unless a.reject{|k,_|k=='alpha4'}==b.reject{|k,_|k=='alpha4'}
puts JSON.generate(scope:'Actual full AMCL readback only; no PF accuracy proof',phase:mode,alpha4:b['alpha4'],all_other_parameters_unchanged:true,pass:true)
PARAMETERS
}
declare -A starts=()
worker_pid=;native_pid=;camera_pid=;bag_pid=;active=false;normal=false;cancel_sequence=0;alpha4_changed=false
state() { local r; [[ -r /proc/$1/stat ]]||return 1;IFS= read -r r < /proc/$1/stat;r=${r##*) };read -ra fields <<< "$r";actual_start=${fields[19]};actual_state=${fields[0]}; }
remember() { state "$1";starts[$1]=$actual_start;printf '{"pid":%s,"start_ticks":"%s"}\n' "$1" "$actual_start" > "$run/$2.token.json"; }
alive() { [[ -n ${1:-} ]] || return 1; [[ -n ${starts[$1]:-} ]] && state "$1" && [[ ${starts[$1]} == "$actual_start" && $actual_state != Z && $actual_state != X ]]; }
mono() { ruby -e 'puts Process.clock_gettime(Process::CLOCK_MONOTONIC)'; }
wait_exit() { local p=$1 limit=$2 out=$3 began rc;began=$(mono);while alive "$p";do
 ruby -e 'exit(Process.clock_gettime(Process::CLOCK_MONOTONIC)-ARGV[0].to_f<ARGV[1].to_f ? 0 : 1)' "$began" "$limit"||return 1
 sleep 0.1;done
 if wait "$p";then rc=0;else rc=$?;fi;printf '%s\n' "$rc" > "$out";
}
cancel_spin() {
 cancel_sequence=$((cancel_sequence+1));set +e
 timeout --signal=TERM --kill-after=2 8 "$cancel" --ros-args -p use_sim_time:=true -p acknowledge_simulation:=true -p action:=spin -p output_path:="$run/cancel-$cancel_sequence.json" 9>&- > "$run/cancel-$cancel_sequence.log" 2>&1
 printf '%s\n' "$?" > "$run/cancel-$cancel_sequence.exit";set -e
}
retire_worker() {
 [[ -n $worker_pid ]]||return 0
 # C++ cancellation is always attempted before TERM of this exact owned worker.
 cancel_spin
 if ! wait_exit "$worker_pid" 5 "$run/retired-worker.exit";then
  alive "$worker_pid"&&kill -TERM "$worker_pid"
  wait_exit "$worker_pid" 5 "$run/retired-worker.exit"||echo 'Owned worker remains; root intervention required' > "$run/NEEDS_ROOT_INTERVENTION.txt"
 fi
 worker_pid=;active=false
}
alpha4_profile() {
 # Called only after actual3sim stopped baseline; no pose reset or PF init.
 timeout --signal=TERM --kill-after=2 15 ros2 param dump /amcl > "$run/amcl-profile-before.yaml" 2> "$run/amcl-profile-before.stderr"
 parameter_check before "$run/amcl-profile-before.yaml"
 alpha4_changed=true # Restore even if setter response is lost after application.
 timeout --signal=TERM --kill-after=2 15 ros2 param set /amcl alpha4 0.2 > "$run/alpha4-set.log" 2>&1
 timeout --signal=TERM --kill-after=2 15 ros2 param dump /amcl > "$run/amcl-profile-active.yaml" 2> "$run/amcl-profile-active.stderr"
 parameter_check active "$run/amcl-profile-before.yaml" "$run/amcl-profile-active.yaml"
}
restore_alpha4() {
 [[ $alpha4_changed == true ]] || return 0
 local status=0
 # Before first set, the actual original is required exactly.001 and saved.
 timeout --signal=TERM --kill-after=2 15 ros2 param set /amcl alpha4 0.001 > "$run/alpha4-restore.log" 2>&1 || status=1
 timeout --signal=TERM --kill-after=2 15 ros2 param dump /amcl > "$run/amcl-profile-restored.yaml" 2> "$run/amcl-profile-restored.stderr" || status=1
 parameter_check restored "$run/amcl-profile-before.yaml" "$run/amcl-profile-restored.yaml" > "$run/alpha4-restore-check.json" 2> "$run/alpha4-restore-check.stderr" || status=1
 if [[ $status == 0 ]];then alpha4_changed=false;else echo 'Alpha4 restore/readback failed; root intervention required' >> "$run/NEEDS_ROOT_INTERVENTION.txt";fi
 return "$status"
}
cleanup() {
 local rc=$?;trap - EXIT INT TERM;set +e
 [[ $active == false ]]||retire_worker
 restore_alpha4 || rc=1
 for kind in camera native bag;do
  case $kind in camera)p=$camera_pid;;native)p=$native_pid;;bag)p=$bag_pid;;esac
  if [[ -n $p ]];then
   if alive "$p";then kill -TERM "$p";fi
   wait_exit "$p" 30 "$run/abort-$kind.exit" || echo "$kind closure unverified" >> "$run/NEEDS_ROOT_INTERVENTION.txt"
  fi
 done
 [[ $normal == true ]]||echo 'INCOMPLETE diagnostic; never mission/view/home success' > "$run/INCOMPLETE.txt"
 printf '%s\n' "$rc" > "$run/driver.exit";exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
cat > "$run/bag-qos.yaml" <<'QOS'
/map:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 1
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
/particle_cloud:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 20
QOS
# Nine required calibration topics plus particles. No backup channel or goals.
setsid ros2 bag record --use-sim-time --node-name r20_two_spin_raw_recorder --disable-keyboard-controls --include-hidden-topics --storage sqlite3 --qos-profile-overrides-path "$run/bag-qos.yaml" --output "$run/raw-bag" --topics /clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel /spin/_action/status /particle_cloud 9>&- > "$run/recorder.log" 2>&1 &
bag_pid=$!;remember "$bag_pid" recorder
ruby - "$run/recorder.log" <<'ARM'
d=Process.clock_gettime(Process::CLOCK_MONOTONIC)+35
loop do
 t=File.read(ARGV[0]);break if %w[/clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel /spin/_action/status /particle_cloud].all?{|s|t.include?("Subscribed to topic '#{s}'")}
 abort 'Raw10 not armed; no motion' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=d;sleep 0.1
end
ARM
setsid "$native" --ros-args -p use_sim_time:=true -p acknowledge_gazebo_validation:=true -p source_identity:="$identity" -p duration_wall_sec:=180.0 -p output_path:="$run/native-poses.jsonl" -p metadata_path:="$run/native-poses.meta.json" 9>&- > "$run/native-poses.log" 2>&1 &
native_pid=$!;remember "$native_pid" native
setsid "$camera" --ros-args -p use_sim_time:=true -p acknowledge_validation:=true -p source_identity:="$identity" -p duration_wall_sec:=180.0 -p output_directory:="$run/camera" -p capture_empty_arrays:=true -p warmup_sim_sec:=7.0 -p maximum_images:=1000 -p maximum_capture_bytes:=268435456 9>&- > "$run/camera.log" 2>&1 &
camera_pid=$!;remember "$camera_pid" camera
ruby - "$run/native-poses.log" "$run/camera.log" "$run/camera/frames.jsonl" <<'READY'
d=Process.clock_gettime(Process::CLOCK_MONOTONIC)+35
loop do
 break if File.read(ARGV[0]).include?('Capture ready: clock progressing and valid native turtlebot4 received.')&&File.read(ARGV[1]).include?('Source-image recorder armed;')&&File.file?(ARGV[2])&&File.size(ARGV[2])>0
 abort 'Native/camera not armed; no motion' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=d;sleep 0.1
end
READY
sensor_gate() {
 local tag=$1 seconds=$2 requests=$3
 "$gate" --ros-args -p use_sim_time:=true -p source_identity:="$identity" -p output_path:="$run/$tag.json" -p minimum_stopped_sim_sec:="$seconds" -p wall_timeout_sec:=30.0 -p nomotion_requests:="$requests" 9>&- > "$run/$tag.log" 2>&1
}
sensor_gate baseline-stopped-and-two-nomotion 3.0 2
if [[ $profile_option == true ]];then
 alpha4_profile
 sensor_gate alpha4-active-stopped-proof 3.0 0
fi
perform_spin() {
 local tag=$1 angle=$2 began rc=0
 alive "$native_pid"&&alive "$camera_pid"&&alive "$bag_pid"||return 1
 active=true
 setsid "$worker" --ros-args -p use_sim_time:=true -p mode:=spin -p angle:="$angle" -p output_path:="$run/$tag.json" 9>&- > "$run/$tag.log" 2>&1 &
 worker_pid=$!;remember "$worker_pid" "$tag";began=$(mono)
 while alive "$worker_pid";do
  if ! alive "$native_pid"||! alive "$camera_pid"||! alive "$bag_pid"||! ruby -e 'exit(Process.clock_gettime(Process::CLOCK_MONOTONIC)-ARGV[0].to_f<60 ? 0 : 1)' "$began";then
   echo 'wall timeout or recorder ended; no next Spin' > "$run/$tag-parent-failure.txt";retire_worker;sensor_gate "$tag-failed-stopped-proof" 3.0 0 || true;return 1
  fi
  sleep 0.1
 done
 if wait "$worker_pid";then rc=0;else rc=$?;fi
 printf '%s\n' "$rc" > "$run/$tag.exit";worker_pid=
 if [[ $rc != 0 ]]||! ruby -rjson -e 'j=JSON.parse(File.read(ARGV[0]));abort "Spin not actual success" unless j["mode"]=="spin"&&j["accepted"]==true&&j["status"]=="success"&&j["sim_started_ns"]>0&&j["sim_finished_ns"]>j["sim_started_ns"]' "$run/$tag.json";then cancel_spin;active=false;sensor_gate "$tag-failed-stopped-proof" 3.0 0 || true;return 1;fi
 active=false
 sensor_gate "$tag-stopped-and-two-nomotion" 3.0 2
 sensor_gate "$tag-ten-sim-stopped-tail" 10.0 0
}
perform_spin spin-plus-half-pi 1.5707963267948966
perform_spin spin-minus-half-pi -1.5707963267948966
restore_alpha4
printf 'true\n' > "$run/both-spin-actions-succeeded.txt"
# Fixed180wall collectors finish naturally; never forge a mission terminal.
wait_exit "$native_pid" 190 "$run/native-poses.exit";native_pid=
wait_exit "$camera_pid" 30 "$run/camera.exit";camera_pid=
if alive "$bag_pid";then kill -TERM "$bag_pid";fi
wait_exit "$bag_pid" 30 "$run/recorder.exit";bag_pid=
[[ "$(cat "$run/native-poses.exit")" == 0 && "$(cat "$run/camera.exit")" == 0 && "$(cat "$run/recorder.exit")" == 0 && -s $run/raw-bag/metadata.yaml ]]
normal=true
