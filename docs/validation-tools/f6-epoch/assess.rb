# Copyright 2026 CSE180 student
# SPDX-License-Identifier: Apache-2.0
# Read-only candidate assessment. Offline checks never constitute live acceptance.
require 'json'
require 'digest'
abort 'Usage: assess.rb FINALIZED_EVIDENCE_DIRECTORY' unless ARGV.size == 1
dir = ARGV.fetch(0)
output = File.join(dir, 'assessment.json')
abort 'Refusing to overwrite assessment evidence' if File.exist?(output)
def finite(v); v.is_a?(Numeric) && v.finite?; end
def vector(v,n); v.is_a?(Array) && v.size == n && v.all? { |x| finite(x) }; end
def source(v); v.is_a?(Integer) && v > 0; end
def finite_tree(v)
  case v
  when Hash; v.values.all? { |x| finite_tree(x) }
  when Array; v.all? { |x| finite_tree(x) }
  when Numeric; finite(v)
  else; true
  end
end
def person(v,id)
  v.is_a?(Hash) && v['id'] == id && v['observations'].is_a?(Integer) && v['observations'] >= 2 && %w[x y z].all? { |k| finite(v[k]) }
end
def cleanup(v)
  v.is_a?(Hash) && %w[cancellation_responses_received nav2_parameters_restored worker_reaped].all? { |k| v[k] == true }
end
def publisher(v,node,type)
  v.is_a?(Hash) && v['node'] == node && v['namespace'] == '/' && v['type'] == type && v['gid'].is_a?(String) && v['gid'].match?(/\A(?:[0-9a-f]{2})+\z/)
end
def transform(v)
  v.is_a?(Hash) && v['parent'] == 'map' && v['child'] == 'odom' && source(v['source_ns']) && vector(v['xyz'],3) && vector(v['quaternion_xyzw'],4) && (v['quaternion_xyzw'].sum { |x| x*x } - 1).abs <= 1e-6
end
def save_new(path,result)
  File.open(path,File::WRONLY|File::CREAT|File::EXCL,0600) { |f| f.puts JSON.pretty_generate(result) }
end
begin
  read = lambda do |name|
    path=File.join(dir,name); raise "Input exceeds64MiB: #{name}" if File.size(path)>67108864
    value=JSON.parse(File.read(path)); raise "Nonfinite numeric input: #{name}" unless finite_tree(value)
    value
  end
  protocol=read.call('protocol.json'); fixture=read.call('fixture.json'); mission=read.call('mission.json')
  observer=read.call('observer.json'); recovery=read.call('recovery/mission.json')
  events=File.readlines(File.join(dir,'mission.json.events.jsonl')).map { |l| JSON.parse(l) }
  lines=File.readlines(File.join(dir,'mission.log'))
  raise 'Expected JSON objects/events' unless [protocol,fixture,mission,observer,recovery].all? { |v| v.is_a?(Hash) } && events.all? { |v| v.is_a?(Hash) && finite_tree(v) }
  raise 'Malformed marker snapshot container' unless fixture['marker_snapshots'].is_a?(Array) && fixture['marker_snapshots'].all? { |v| v.is_a?(Hash) }
  raise 'Malformed observer status container' unless observer.fetch('raw_status_arrays',[]).is_a?(Array) && observer.fetch('raw_status_arrays',[]).all? { |v| v.is_a?(Hash) }
rescue StandardError => error
  save_new(output,{kind:'offline_candidate_assessment_not_acceptance',checks:{input_files_valid:false},status:'INCOMPLETE_OR_CONTRADICTED',input_errors:[error.message],acceptance_PASS_claimed:false,pending_queue:{status:'UNVERIFIED',nonempty_live_queue_at_injection_proved:false}})
  exit 1
end
proof=fixture['injection_prerequisite'].is_a?(Hash) ? fixture['injection_prerequisite'] : {}
id=proof['confirmed_id']; injected=fixture['injection_start'].is_a?(Hash) ? fixture['injection_start'] : {}; injection_ns=injected['sim_ns']
epoch=events.find { |r| r['event']=='localization_discontinuity' && finite(r['translation_at_base_m']) && r['translation_at_base_m']>0.5 && source(r['sim_ns']) && source(injection_ns) && r['sim_ns']>=injection_ns }
epoch_ns=epoch && epoch['sim_ns']
invalidated=events.find { |r| r['event']=='epoch_invalidated' && source(r['sim_ns']) && epoch_ns && r['sim_ns']>=epoch_ns }
epoch_line=lines.index do |l|
  match=/Mission (\{.*\})\s*$/.match(l)
  begin; r=match && JSON.parse(match[1]); r && epoch && r['event']==epoch['event'] && r['sim_ns']==epoch_ns
  rescue JSON::ParserError; false; end
end
post=epoch_line ? lines[(epoch_line+1)..] : []
archives=post.filter_map do |l|
  match=/Perception reset archive:\s*(\[.*\])\s*$/.match(l)
  begin; match && JSON.parse(match[1]); rescue JSON::ParserError; nil; end
end
snapshots=fixture['marker_snapshots'].is_a?(Array) ? fixture['marker_snapshots'] : []
marker_clear=snapshots.any? { |r| r['deleteall']==true && r['add_ids']==[] && r['after_injection_started']==true && epoch_ns && source(r['source_ns']) && r['source_ns']>=epoch_ns && source(r.dig('receipt','sim_ns')) && r.dig('receipt','sim_ns')>=epoch_ns && publisher(r['publisher'],'search','visualization_msgs/msg/MarkerArray') }
checks={}; errors={}
check=lambda do |name,&block|
  begin; checks[name]=block.call==true
  rescue StandardError=>e; checks[name]=false; errors[name]=e.message; end
end
check.call(:identity_matches) do
  cid=protocol['source_identity']; cid.is_a?(String) && cid.match?(/\A[0-9a-f]{64}\z/) && [mission['source_identity'],fixture['source_context_identity'],observer['source_identity'],recovery['source_identity']].all? { |v| v==cid }
end
check.call(:actual_guarded_positive_before_injection) do
  home=proof.fetch('home_recorded'); hs=home.fetch('pose_source_ns'); verified=proof.dig('verified_at','sim_ns'); obs=proof.fetch('distinct_source_observations'); ms=proof['marker_source_ns']; mr=proof['marker_add_receipt_ns']
  fixture['guard_capability']=='confirmed_prerequisite_guard_v1' && proof['guard']=='confirmed_prerequisite_guard_v1' && proof.dig('configuration','source_identity')==protocol['source_identity'] && home['event']=='home_recorded' && %w[x y yaw].all? { |k| finite(home.fetch('home')[k]) } && source(hs) && id.is_a?(Integer) && id>=0 && source(verified) && source(injection_ns) && verified<=injection_ns && injection_ns-verified<=5000000000 && obs.is_a?(Array) && obs.size>=2 && obs.map { |r| r['source_ns'] }.uniq.size==obs.size && obs.sort_by { |r| r.fetch('source_ns') }.each_with_index.all? { |r,i| r['observations']==i+1 && r['confirmed']==(i>=1) && finite(r['depth_dt_ms']) && r['depth_dt_ms'].abs<=20.0 && finite(r['arrival_age_sim_sec']) && r['arrival_age_sim_sec'].between?(0,5) && r['valid_pixels'].is_a?(Integer) && r['total_pixels'].is_a?(Integer) && r['valid_pixels']>=25 && r['total_pixels']>=r['valid_pixels'] && r['valid_pixels'].to_f/r['total_pixels']>=0.25 } && obs.all? { |r| r['id']==id && source(r['source_ns']) && r['source_ns']>hs && r['source_ns']<=verified && vector(r['xyz'],3) && r['observations'].is_a?(Integer) && r['observations']>=1 && [true,false].include?(r['confirmed']) } && obs.max_by { |r| r['source_ns'] }['confirmed']==true && obs.max_by { |r| r['source_ns'] }['observations']>=2 && verified-obs.map { |r| r['source_ns'] }.max<=5000000000 && [ms,mr].all? { |t| source(t) && t>=hs && t<=verified && verified-t<=5000000000 } && publisher(proof['marker_publisher'],'search','visualization_msgs/msg/MarkerArray') && snapshots.any? { |r| r['after_injection_started']==false && r['add_ids'].is_a?(Array) && r['add_ids'].include?(id) && r['source_ns']==ms && r.dig('receipt','sim_ns')==mr }
end
check.call(:actual_fault_and_original_AMCL_resume) do
  restored=fixture.fetch('first_restored_amcl')
  fixture['status']=='injection_and_resume_observed' && fixture['validation_only']==true && fixture['use_sim_time']==true && fixture['acknowledge_validation']==true && fixture['truth_access']==false && fixture['goals_sent']==0 && fixture['initial_poses_sent']==0 && fixture['injection_observed']==true && fixture['injection_window_finished']==true && fixture['restored_amcl_transforms'].is_a?(Integer) && fixture['restored_amcl_transforms']>0 && fixture['owned_relay_publisher_released']==true && fixture['sample_records_truncated']==false && fixture['injection_x_offset_m']==0.8 && fixture['injection_window_wall_sec']==2.0 && transform(restored['transform']) && publisher(restored['publisher'],'amcl','tf2_msgs/msg/TFMessage') && finite(injected['wall_sec']) && finite(restored.dig('receipt','wall_sec')) && restored.dig('receipt','wall_sec')-injected['wall_sec']>=2.0
end
check.call(:exact_point8_offset_original_stamp_rotation) do
  samples=fixture.fetch('injected_samples'); samples.is_a?(Array) && !samples.empty? && samples.all? do |r|
    a=r['after']; b=r['before']; transform(a) && transform(b) && a['source_ns']==b['source_ns'] && a['quaternion_xyzw']==b['quaternion_xyzw'] && (a['xyz'][0]-b['xyz'][0]-0.8).abs<=1e-9 && a['xyz'][1..]==b['xyz'][1..] && publisher(r['publisher'],'amcl','tf2_msgs/msg/TFMessage')
  end
end
check.call(:explicit_epoch_correction_and_reference) { epoch && vector(epoch['previous'],3) && vector(epoch['current'],3) && vector(epoch['odom_reference_xy'],2) && source(epoch['odom_reference_source_ns']) && invalidated.is_a?(Hash) }
check.call(:recorded_home_invalidated) { mission['home_recorded']==true && mission['home_epoch_valid']==false && mission['home_navigation_action_succeeded']==false }
check.call(:confirmed_person_in_quarantine_archive) do
  events.any? { |r| %w[localization_discontinuity epoch_invalidated].include?(r['event']) && source(r['sim_ns']) && epoch_ns && r['sim_ns']>=epoch_ns && r.fetch('quarantined_people',[]).any? { |p| person(p,id) } } && archives.any? { |v| v.is_a?(Array) && v.any? { |p| person(p,id) } }
end
check.call(:reset_archive_and_clearing_logged) { epoch_line.is_a?(Integer) && !archives.empty? && post.any? { |l| l.include?('Clearing perception:') } }
check.call(:no_person_remaining_after_reset) { mission['people']==[] }
check.call(:deleteall_only_after_epoch) { marker_clear && fixture['marker_snapshot_overflow']==0 }
check.call(:no_post_epoch_person_acceptance) { epoch_line.is_a?(Integer) && !post.any? { |l| l.include?('Observation source=') } }
check.call(:no_post_epoch_view_credit) { source(epoch_ns) && !events[(events.index(epoch)+1)..].any? { |r| r['event']=='view_completed' } }
check.call(:explicit_failed_not_complete) { mission['status']=='failed' && mission['reason'].is_a?(String) && mission['reason'].match?(/\A(?:epoch_invalidated|localization_discontinuity)/) && mission['views_completed'].is_a?(Integer) && mission['views_required'].is_a?(Integer) && mission['views_completed']>=0 && mission['views_required']>0 && mission['views_completed']<mission['views_required'] }
check.call(:actual_selected_goal_and_stop) { observer['pass_expected_action_and_stop']==true }
check.call(:cleanup_acknowledged) { mission['stopped']==true && cleanup(mission['cleanup']) }
check.call(:ordinary_unremapped_restart) do
  recovery['status']=='completed' && recovery['views_completed']==8 && recovery['views_required']==8 && recovery['home_recorded']==true && recovery['home_epoch_valid']==true && recovery['home_navigation_action_succeeded']==true && recovery['stopped']==true && recovery.dig('return','action_result')=='success' && finite(recovery['home_xy_tolerance_m']) && recovery['home_xy_tolerance_m']>0 && recovery['home_xy_tolerance_m']<=0.25 && finite(recovery['home_yaw_tolerance_rad']) && recovery['home_yaw_tolerance_rad']>0 && recovery['home_yaw_tolerance_rad']<=0.10 && finite(recovery.dig('return','xy_error')) && recovery.dig('return','xy_error').between?(0,recovery['home_xy_tolerance_m']) && finite(recovery.dig('return','yaw_error')) && recovery.dig('return','yaw_error').between?(0,recovery['home_yaw_tolerance_rad']) && cleanup(recovery['cleanup'])
end
at=observer.fetch('raw_status_arrays',[]).select { |r| source(r['arrival_sim_ns']) && source(injection_ns) && r['arrival_sim_ns']<=injection_ns }
active=at.group_by { |r| r['action'] }.values.flat_map { |rows| rows.last.fetch('goals',[]).select { |g| [1,2,3].include?(g['status']) }.map { |g| g.merge('action'=>rows.last['action']) } }
pending=lines.filter_map { |l| match=/Perception: .*pending=(\d+)/.match(l); match && match[1].to_i }
ready=checks.values.all? { |v| v==true }
result={kind:'offline_candidate_assessment_not_acceptance',synthetic_input:protocol['synthetic_offline']==true,checks:checks,check_errors:errors,status:ready ? 'READY_FOR_ROOT_REVIEW':'INCOMPLETE_OR_CONTRADICTED',acceptance_PASS_claimed:false,actual_active_goals_at_injection:active,positive_guard:proof,pending_queue:{status:'UNVERIFIED',reported_pending_counts:pending,nonempty_live_queue_at_injection_proved:false,scope:'Status samples do not pin a nonempty queue to injection; no live pending-queue clearing claim follows.'},limitations:['Offline assessment is not live execution or acceptance.','Normal snapshots include DELETEALL plus ADD; clearing needs an empty post-epoch snapshot.','Raw TF/marker bag requires independent review; this assessor does not decode it.','Ordinary restart must separately be corroborated as unremapped.','No person accuracy or nonempty pending-queue clearing follows.'],artifacts:Dir.glob(File.join(dir,'**','*')).select { |p| File.file?(p) }.map { |p| {path:p,sha256:Digest::SHA256.file(p).hexdigest} }}
save_new(output,result)
exit(ready ? 0 : 1)
