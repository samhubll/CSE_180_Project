#!/usr/bin/env bash
set -eo pipefail
run=${1:?new prepared run}
source /tmp/cse180-validation/runtime-env.bash
cd /MRTP/CSE180/src/CSE_180_Project
identity=$(cat "$run/source-identity.txt")
[[ "$identity" == "$(ruby scripts/acceptance-results.rb --identity)" ]]
ruby /tmp/cse180-e5-e6-depth10-9df-prep-20261203/check-build.rb > "$run/current-build-receipt.json"
rg -q -F "$identity" "$CSE180_WS/build/search/source_identity.cpp"
pgrep -f '[l]ib/search/search' > "$run/existing-search.txt" && exit 125
detector=$(ruby -rjson -e 'print JSON.parse(File.read(ARGV[0])).fetch("detector_owner")' "$run/root-review.json")
[[ -f "$detector/detector.log" ]]
rg -q 'PERFORMANCE ' "$detector/detector.log"
timeout --signal=TERM --kill-after=3 45 ros2 param dump /amcl > "$run/amcl-before.yaml" 2> "$run/amcl-before.stderr"
ruby -ryaml - "$run/amcl-before.yaml" <<'PROFILE'
p=YAML.safe_load(File.read(ARGV[0])).fetch('/amcl').fetch('ros__parameters')
expected={'alpha4'=>0.2,'alpha1'=>0.2,'alpha2'=>0.2,'alpha3'=>0.02,'alpha5'=>0.2,'laser_max_range'=>20.0,'max_beams'=>180,'laser_model_type'=>'likelihood_field_prob','z_hit'=>0.5,'z_rand'=>0.5,'use_sim_time'=>true,'set_initial_pose'=>false}
abort "Actual AMCL candidate differs: #{expected.reject{|k,v|p[k]==v}}" unless expected.all?{|k,v|p[k]==v}
PROFILE
timeout --signal=TERM --kill-after=3 45 ros2 param dump /behavior_server > "$run/behavior-before.yaml" 2> "$run/behavior-before.stderr"
ruby -ryaml - "$run/behavior-before.yaml" <<'BEHAVIOR'
p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
abort 'Spin candidate differs' unless p['use_sim_time']==true && p['min_rotational_vel']==0.1 && p['max_rotational_vel']==0.6 && p['rotational_acc_lim']==0.5
BEHAVIOR
timeout --signal=TERM --kill-after=3 45 ros2 param dump /controller_server > "$run/controller-before.yaml" 2> "$run/controller-before.stderr"
ruby -ryaml - "$run/controller-before.yaml" <<'GOAL'
p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
g=p.fetch('general_goal_checker')
abort 'Original heading critic disabled before mission' unless p.fetch('FollowPath').fetch('GoalAngleCritic').fetch('enabled')==true
abort 'Stable goal plugin profile differs' unless p['use_sim_time']==true && g['plugin']=='search::StableGoalChecker' && g['settle_duration']==1.0 && g['trans_stopped_velocity']==0.01 && g['rot_stopped_velocity']==0.02
GOAL
timeout --signal=TERM --kill-after=3 45 ros2 param describe /controller_server general_goal_checker.settle_duration > "$run/settle-duration-descriptor.txt" 2> "$run/settle-duration-descriptor.stderr"
ruby -rjson -rdigest - "$run" <<'LOADED'
b=ARGV[0];sid=File.read('/tmp/cse180-validation/20261203-a956-resumed-world-01/warehouse/session.ready').split.last
lib=File.realpath('/MRTP/CSE180/install/search/lib/libstable_goal_checker.so')
rows=Dir.glob('/proc/[0-9]*/stat').filter_map do|p|
 begin
  x=File.read(p).split(') ',2).last.split;next unless x[3]==sid
  pid=p.split('/')[2];matches=File.readlines('/proc/'+pid+'/maps').select{|l|l.include?(lib)};next if matches.empty?
  {pid:pid.to_i,start_ticks:x[19],argv:File.binread('/proc/'+pid+'/cmdline').split(0.chr),mapped_library_lines:matches}
 rescue Errno::ENOENT,Errno::EACCES;nil;end
end
abort 'Stable plugin library not loaded in exactly one owned process' unless rows.size==1
text=File.read(b+'/settle-duration-descriptor.txt');abort 'Settle duration not actually read only' unless text.match?(/Read only:\s*true/i)
File.write(b+'/goal-checker-runtime.json',JSON.pretty_generate({owned_world_session:sid,library:lib,sha256:Digest::SHA256.file(lib).hexdigest,settle_duration_read_only:true,processes:rows})+"\n")
LOADED
for manager in lifecycle_manager_navigation lifecycle_manager_localization; do
 timeout --signal=TERM --kill-after=3 45 ros2 param dump "/$manager" > "$run/$manager-before.yaml" 2> "$run/$manager-before.stderr"
 ruby -ryaml - "$run/$manager-before.yaml" <<'MANAGER'
p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
abort 'Manager startup override missing' unless p['use_sim_time']==true && p['bond_timeout']==15.0
MANAGER
done
timeout --signal=TERM --kill-after=3 45 ros2 param dump /person_detector > "$run/detector-before.yaml" 2> "$run/detector-before.stderr"
ruby -ryaml - "$run/detector-before.yaml" <<'DETECTOR'
p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters');e={'use_sim_time'=>true,'confidence_threshold'=>0.5,'cpu_threads'=>1,'inference_size'=>640,'max_rate_hz'=>2.0,'device'=>'cpu'};abort 'Actual detector profile differs' unless e.all?{|k,v|p[k]==v}
DETECTOR

timeout --signal=TERM --kill-after=3 45 ros2 param dump /bt_navigator > "$run/bt-before.yaml" 2> "$run/bt-before.stderr"
ruby -ryaml - "$run/bt-before.yaml" <<'BT'
p=YAML.safe_load(File.read(ARGV[0])).fetch('/bt_navigator').fetch('ros__parameters');raise 'Actual BTprofile differs' unless p['use_sim_time']==true&&p['default_server_timeout']==200&&p['bt_loop_duration']==10&&p['wait_for_service_timeout']==1000
BT
