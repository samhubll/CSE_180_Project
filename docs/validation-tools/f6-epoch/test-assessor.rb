# Copyright 2026 CSE180 student
# SPDX-License-Identifier: Apache-2.0
# Synthetic offline fixtures ONLY. No ROS, Gazebo, motion or real positive evidence.
require 'json'
require 'digest'
require 'tmpdir'
require 'fileutils'
require 'rbconfig'
assessor=File.join(__dir__, 'assess.rb')
root=Dir.mktmpdir('cse180-f6-assessment-synthetic-','/tmp')
ns=1_000_000_000; cid='a'*64; id=3
provider=lambda { |node,type| {'node'=>node,'namespace'=>'/','gid'=>'ab'*24,'type'=>type,'verified_at'=>{'sim_ns'=>19*ns}} }
marker_provider=provider.call('search','visualization_msgs/msg/MarkerArray'); amcl_provider=provider.call('amcl','tf2_msgs/msg/TFMessage')
track={'id'=>id,'observations'=>2,'x'=>4.0,'y'=>5.0,'z'=>1.0}
epoch={'event'=>'localization_discontinuity','sim_ns'=>21*ns+100_000_000,'translation_at_base_m'=>0.8,'previous'=>[0,0,0],'current'=>[0.8,0,0],'odom_reference_xy'=>[2,3],'odom_reference_source_ns'=>21*ns,'quarantined_people'=>[track]}
invalid={'event'=>'epoch_invalidated','sim_ns'=>21*ns+110_000_000,'quarantined_people'=>[track]}
home={'event'=>'home_recorded','pose_source_ns'=>10*ns,'home'=>{'x'=>2.0,'y'=>3.0,'yaw'=>0.0}}
observations=[15,19].each_with_index.map { |sec,i| {'id'=>id,'source_ns'=>sec*ns,'xyz'=>[4.0,5.0,1.0],'observations'=>i+1,'confirmed'=>i==1,'depth_dt_ms'=>0.0,'arrival_age_sim_sec'=>0.3,'valid_pixels'=>30,'total_pixels'=>60} }
proof={'guard'=>'confirmed_prerequisite_guard_v1','configuration'=>{'source_identity'=>cid},'home_recorded'=>home,'confirmed_id'=>id,'distinct_source_observations'=>observations,'marker_source_ns'=>19*ns,'marker_add_receipt_ns'=>19*ns+100_000_000,'marker_publisher'=>marker_provider,'verified_at'=>{'sim_ns'=>20*ns}}
tf={'parent'=>'map','child'=>'odom','source_ns'=>22*ns,'xyz'=>[1.0,2.0,0.0],'quaternion_xyzw'=>[0,0,0,1]}; shifted=Marshal.load(Marshal.dump(tf)); shifted['xyz'][0]+=0.8
snapshots=[{'deleteall'=>true,'add_ids'=>[id],'source_ns'=>19*ns,'receipt'=>{'sim_ns'=>19*ns+100_000_000},'after_injection_started'=>false,'publisher'=>marker_provider},{'deleteall'=>true,'add_ids'=>[],'source_ns'=>21*ns+200_000_000,'receipt'=>{'sim_ns'=>21*ns+210_000_000},'after_injection_started'=>true,'publisher'=>marker_provider}]
fixture={'source_context_identity'=>cid,'guard_capability'=>'confirmed_prerequisite_guard_v1','injection_prerequisite'=>proof,'injection_start'=>{'sim_ns'=>21*ns,'wall_sec'=>10.0},'status'=>'injection_and_resume_observed','validation_only'=>true,'use_sim_time'=>true,'acknowledge_validation'=>true,'truth_access'=>false,'goals_sent'=>0,'initial_poses_sent'=>0,'injection_observed'=>true,'injection_window_finished'=>true,'restored_amcl_transforms'=>1,'owned_relay_publisher_released'=>true,'sample_records_truncated'=>false,'injection_x_offset_m'=>0.8,'injection_window_wall_sec'=>2.0,'first_restored_amcl'=>{'transform'=>tf,'publisher'=>amcl_provider,'receipt'=>{'sim_ns'=>24*ns,'wall_sec'=>12.1}},'injected_samples'=>[{'before'=>tf,'after'=>shifted,'publisher'=>amcl_provider}],'marker_snapshots'=>snapshots,'marker_snapshot_overflow'=>0}
clean={'cancellation_responses_received'=>true,'nav2_parameters_restored'=>true,'worker_reaped'=>true}
mission={'source_identity'=>cid,'status'=>'failed','reason'=>'epoch_invalidated_test','home_recorded'=>true,'home_epoch_valid'=>false,'home_navigation_action_succeeded'=>false,'people'=>[],'views_completed'=>1,'views_required'=>8,'stopped'=>true,'cleanup'=>clean}
recovery={'source_identity'=>cid,'status'=>'completed','views_completed'=>8,'views_required'=>8,'home_recorded'=>true,'home_epoch_valid'=>true,'home_navigation_action_succeeded'=>true,'stopped'=>true,'home_xy_tolerance_m'=>0.25,'home_yaw_tolerance_rad'=>0.1,'return'=>{'action_result'=>'success','xy_error'=>0.1,'yaw_error'=>0.05},'cleanup'=>clean}
base={'protocol'=>{'synthetic_offline'=>true,'source_identity'=>cid},'fixture'=>fixture,'mission'=>mission,'observer'=>{'source_identity'=>cid,'pass_expected_action_and_stop'=>true,'raw_status_arrays'=>[]},'recovery'=>recovery,'events'=>[{'event'=>'view_completed','sim_ns'=>18*ns},epoch,invalid],'log'=>["Mission #{JSON.generate(epoch)}","Mission #{JSON.generate(invalid)}","Perception reset archive: #{JSON.generate([track])}",'Clearing perception: localization epoch invalidated','Perception: images=2 observations=2 confirmed=0 pending=0 depth_buffer=0']}
cases=[]
add=lambda { |name,expected,failed_check=nil,&mutate| cases<<[name,expected,failed_check,mutate] }
add.call('baseline_synthetic_valid',0)
add.call('empty_pending_remains_unverified',0)
add.call('same_stamp_view_before_epoch_is_not_post_epoch_credit',0) { |j|j['events'][0]['sim_ns']=21*ns+100_000_000 }
add.call('nonempty_status_without_injection_witness_remains_unverified',0) { |j| j['log'][-1]=j['log'][-1].sub('pending=0','pending=7') }
add.call('no_quarantine',1,'confirmed_person_in_quarantine_archive') { |j|j['events'].each { |r|r.delete('quarantined_people') };j['log'][2]='Perception reset archive: []' }
add.call('event_claim_without_archive',1,'confirmed_person_in_quarantine_archive') { |j|j['log'][2]='Perception reset archive: []' }
add.call('missing_DELETEALL',1,'deleteall_only_after_epoch') { |j|j['fixture']['marker_snapshots'][1]['deleteall']=false }
add.call('normal_DELETEALL_plus_ADD',1,'deleteall_only_after_epoch') { |j|j['fixture']['marker_snapshots'][1]['add_ids']=[id] }
add.call('empty_snapshot_before_epoch',1,'deleteall_only_after_epoch') { |j|j['fixture']['marker_snapshots'][1]['source_ns']=20*ns }
add.call('not_stopped',1,'cleanup_acknowledged') { |j|j['mission']['stopped']=false }
add.call('cleanup_failure',1,'cleanup_acknowledged') { |j|j['mission']['cleanup']['worker_reaped']=false }
add.call('empty_cleanup_is_not_success',1,'cleanup_acknowledged') { |j|j['mission']['cleanup']={} }
add.call('string_cleanup_is_not_true',1,'cleanup_acknowledged') { |j|j['mission']['cleanup']['worker_reaped']='true' }
add.call('home_epoch_still_valid',1,'recorded_home_invalidated') { |j|j['mission']['home_epoch_valid']=true }
add.call('wrong_offset',1,'exact_point8_offset_original_stamp_rotation') { |j|j['fixture']['injected_samples'][0]['after']['xyz'][0]=1.7 }
add.call('nonfinite_offset_field',1,'exact_point8_offset_original_stamp_rotation') { |j|j['fixture']['injected_samples'][0]['before']['xyz'][0]='not_finite' }
add.call('changed_source_stamp',1,'exact_point8_offset_original_stamp_rotation') { |j|j['fixture']['injected_samples'][0]['after']['source_ns']+=1 }
add.call('nonunit_quaternion',1,'exact_point8_offset_original_stamp_rotation') { |j|j['fixture']['injected_samples'][0]['after']['quaternion_xyzw']=[0,0,0,2] }
add.call('missing_prerequisite',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']={} }
add.call('wrong_observation_ID',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][0]['id']=4 }
add.call('duplicate_source_image',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][0]['source_ns']=19*ns }
add.call('missing_home_pose',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['home_recorded']={} }
add.call('count_jump_is_not_two_observations',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][1]['observations']=9 }
add.call('depth_mismatch',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][1]['depth_dt_ms']=20.001 }
add.call('insufficient_depth_support',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][1]['valid_pixels']=24 }
add.call('insufficient_depth_fraction',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][1]['total_pixels']=121 }
add.call('expired_observation',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['distinct_source_observations'][1]['arrival_age_sim_sec']=5.001 }
add.call('missing_positive_marker',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['marker_snapshots'][0]['add_ids']=[] }
add.call('proof_after_injection',1,'actual_guarded_positive_before_injection') { |j|j['fixture']['injection_prerequisite']['verified_at']['sim_ns']=22*ns }
add.call('truthy_injection_string',1,'actual_fault_and_original_AMCL_resume') { |j|j['fixture']['injection_observed']='false' }
add.call('missing_epoch_reference',1,'explicit_epoch_correction_and_reference') { |j|j['events'][1].delete('odom_reference_xy') }
add.call('post_epoch_acceptance',1,'no_post_epoch_person_acceptance') { |j|j['log']<<'Observation source=22.000000000 map=(4,5,1) id=3 images=3 confirmed=yes' }
add.call('post_epoch_view_same_stamp',1,'no_post_epoch_view_credit') { |j|j['events']<<{'event'=>'view_completed','sim_ns'=>21*ns+100_000_000} }
add.call('missing_epoch_invalidation',1,'explicit_epoch_correction_and_reference') { |j|j['events'].pop }
add.call('recovery_yaw_failure',1,'ordinary_unremapped_restart') { |j|j['recovery']['return']['yaw_error']=0.100001 }
add.call('empty_recovery_cleanup',1,'ordinary_unremapped_restart') { |j|j['recovery']['cleanup']={} }
add.call('incomplete_recovery_route',1,'ordinary_unremapped_restart') { |j|j['recovery']['views_required']=16 }
add.call('invalid_identity',1,'identity_matches') { |j|j['protocol']['source_identity']='bad' }
add.call('wrong_log_epoch_alignment',1,'reset_archive_and_clearing_logged') { |j|j['log'][0]='Mission {"event":"localization_discontinuity","sim_ns":20000000000}' }
add.call('malformed_fixture_root',1,'input_files_valid') { |j|j['fixture']=[] }
add.call('malformed_marker_container',1,'input_files_valid') { |j|j['fixture']['marker_snapshots']=[nil] }
rows=cases.map do |name,expected,failed,mutate|
 j=Marshal.load(Marshal.dump(base)); mutate.call(j) if mutate
 dir=File.join(root,name);FileUtils.mkdir_p(File.join(dir,'recovery'))
 %w[protocol fixture mission observer].each { |key|File.write(File.join(dir,key+'.json'),JSON.generate(j[key])+"\n") }
 File.write(File.join(dir,'recovery/mission.json'),JSON.generate(j['recovery'])+"\n")
 File.write(File.join(dir,'mission.json.events.jsonl'),j['events'].map { |r|JSON.generate(r) }.join("\n")+"\n")
 File.write(File.join(dir,'mission.log'),j['log'].join("\n")+"\n")
 ok=system(RbConfig.ruby,assessor,dir,out:File.join(dir,'command.stdout'),err:File.join(dir,'command.stderr'));rc=$?.exitstatus
 result=JSON.parse(File.read(File.join(dir,'assessment.json')))
 valid=rc==expected && result['acceptance_PASS_claimed']==false && result.dig('pending_queue','status')=='UNVERIFIED' && result.dig('pending_queue','nonempty_live_queue_at_injection_proved')==false
 valid &&=result.dig('checks',failed)==false if failed
 valid &&=result['synthetic_input']==true if expected==0
 {case:name,expected_exit:expected,actual_exit:rc,expected_failed_check:failed,passed:valid,assessment:File.join(dir,'assessment.json')}
end
# JSON exponent overflow and invalid NaN syntax must fail closed with saved diagnostics.
['1e309','NaN'].each do |bad|
 name=bad=='NaN' ? 'invalid_JSON_NaN':'numeric_infinity';dir=File.join(root,name);FileUtils.cp_r(File.join(root,'baseline_synthetic_valid'),dir);File.delete(File.join(dir,'assessment.json'))
 path=File.join(dir,'fixture.json');text=File.read(path);text.sub!('"xyz":[1.0,2.0,0.0]',"\"xyz\":[#{bad},2.0,0.0]");File.write(path,text)
 system(RbConfig.ruby,assessor,dir,out:File.join(dir,'command.stdout'),err:File.join(dir,'command.stderr'));rc=$?.exitstatus;r=JSON.parse(File.read(File.join(dir,'assessment.json')))
 rows<<{case:name,expected_exit:1,actual_exit:rc,passed:rc==1 && r['acceptance_PASS_claimed']==false && r['status']=='INCOMPLETE_OR_CONTRADICTED',assessment:File.join(dir,'assessment.json')}
end
result={scope:'SYNTHETIC OFFLINE ASSESSOR TESTS ONLY; no live ROS/Gazebo/positive person or fault-handling claim',ROS_initialized:false,live_execution:false,acceptance_PASS_claimed:false,commands:[RbConfig.ruby+' -c '+assessor,RbConfig.ruby+' '+__FILE__,RbConfig.ruby+' '+assessor+' EACH_NEW_SYNTHETIC_DIRECTORY'],assessor_sha256:Digest::SHA256.file(assessor).hexdigest,helper_sha256:Digest::SHA256.file(__FILE__).hexdigest,cases:rows.size,passed:rows.all? { |r|r[:passed] },results:rows}
File.write(File.join(root,'results.json'),JSON.pretty_generate(result)+"\n")
puts JSON.generate(result.slice(:scope,:cases,:passed).merge(results:File.join(root,'results.json'),failed:rows.reject { |r|r[:passed] }))
exit(result[:passed] ? 0:1)
