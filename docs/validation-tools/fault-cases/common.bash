# Sourced by candidate runners; defining these functions runs no fault case.
fault_cases_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
fault_repo_root=$(cd -- "$fault_cases_dir/../../.." && pwd)
fault_had_nounset=false
[[ $- == *u* ]] && fault_had_nounset=true
# ROS/colcon setup files reference optional variables without nounset defaults.
set +u
source "$fault_repo_root/scripts/ros-env.bash"
fault_source_rc=$?
if [[ "$fault_had_nounset" == true ]]; then set -u; fi
if (( fault_source_rc != 0 )); then return "$fault_source_rc"; fi
validation_tools=${CSE180_VALIDATION_TOOLS_DIR:-/tmp/cse180-validation-tools}

capture_amcl_profile() {
 local directory=$1 began=$SECONDS started rc
 started=$(date -u +%Y-%m-%dT%H:%M:%SZ)
 # Read only. Failure is retained explicitly rather than replacing parameters.
 if timeout --signal=TERM --kill-after=2 12 ros2 param dump /amcl \
   > "$directory/amcl-before.yaml" 2> "$directory/amcl-before.stderr"; then
  rc=0
 else
  rc=$?
 fi
 printf '%s\n' "$rc" > "$directory/amcl-before.exit"
 ruby -rjson -ryaml -rdigest - "$directory" "$rc" "$started" "$((SECONDS-began))" <<'RUBY'
directory,rc,started,wall=ARGV
path=File.join(directory,'amcl-before.yaml')
record={kind:'read_only_actual_amcl_profile_before_case',started_at_utc:started,
  elapsed_wall_sec:Integer(wall),exit_code:Integer(rc),query:['ros2','param','dump','/amcl'],
  parameters_changed:false,raw_path:path,raw_sha256:Digest::SHA256.file(path).hexdigest,
  status:'UNAVAILABLE_OR_INVALID',actual_parameters:{}}
begin
  document=YAML.safe_load(File.read(path),permitted_classes:[],aliases:false)
  raise 'AMCL parameter dump did not succeed' unless Integer(rc)==0
  node,entry=document.find{|_,v|v.is_a?(Hash)&&v['ros__parameters'].is_a?(Hash)}
  raise 'No actual ros__parameters mapping' unless entry
  parameters=entry.fetch('ros__parameters')
  keys=%w[alpha1 alpha2 alpha3 alpha4 alpha5 robot_model_type update_min_a update_min_d
    transform_tolerance odom_frame_id base_frame_id global_frame_id use_sim_time]
  record.merge!(status:'ACTUAL_PROFILE_CAPTURED',node:node,
    actual_parameters:parameters.select{|key,_|keys.include?(key)},parameter_count:parameters.size)
rescue StandardError => error
  record[:reason]=error.message
end
File.open(File.join(directory,'amcl-before.json'),File::WRONLY|File::CREAT|File::EXCL,0600) do |file|
  file.puts JSON.pretty_generate(record)
end
warn 'AMCL profile unavailable; inspect retained query evidence before acceptance.' unless record[:status]=='ACTUAL_PROFILE_CAPTURED'
RUBY
}
