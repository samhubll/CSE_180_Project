#!/usr/bin/env ruby
require 'json'
require 'digest'
require 'time'
ROOT=File.expand_path('../../..', __dir__)
def mono; Process.clock_gettime(Process::CLOCK_MONOTONIC); end
def read_json(path); JSON.parse(File.read(path)); end
def write_new(path,value)
 File.open(path,File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.write(JSON.pretty_generate(value)+"\n")}
end
def process_row(pid)
 pid=Integer(pid); raw=File.read("/proc/#{pid}/stat"); fields=raw.sub(/\A\d+\s+\(.*\)\s+/,'').split
 {pid:pid,start_ticks:fields.fetch(19),state:fields.fetch(0),argv:File.binread("/proc/#{pid}/cmdline").split("\0")}
end
def events(path)
 return [] unless File.file?(path)
 File.foreach(path).filter_map{|l|next unless l.end_with?("\n");JSON.parse(l)}
end
def stamp; {utc:Time.now.utc.iso8601(6),monotonic_sec:mono}; end
mode=ARGV.shift
case mode
when 'process'
 p=process_row(ARGV.fetch(0));write_new(ARGV.fetch(1),p.merge(stamp))
when 'verify-process'
 p=process_row(ARGV.fetch(0)); expected=read_json(ARGV.fetch(1));abort 'PID was reused' unless p[:pid]==expected.fetch('pid')&&p[:start_ticks]==expected.fetch('start_ticks');abort 'Zombie process' if p[:state]=='Z'
 role=ARGV.fetch(2);argv=p[:argv]
 okay=case role
 when 'detector';argv.any?{|s|s.end_with?('/install/detector/lib/detector/detector')}
 when 'depth';argv.any?{|s|s.end_with?('/ros_gz_image/image_bridge')}&&argv.include?('/rgbd_camera/depth_image')
 when 'mission';argv.any?{|s|s.end_with?('/install/search/lib/search/search')}
 else;false
 end
 abort "Unexpected #{role} process" unless okay
when 'state'
 puts process_row(ARGV.fetch(0)).fetch(:state)
when 'record'
 path,label,dir=ARGV; row=stamp.merge(event:label)
 if dir
  a=events(File.join(dir,'mission.json.events.jsonl'));row[:last_mission_event]=a.last;row[:last_mission_state]=a.reverse.find{|v|v['event']=='state'};row[:sim_floor_ns]=a.last&&a.last['sim_ns']
 end
 File.open(path,'a',0600){|f|f.puts(row.to_json)}
when 'wait'
 predicate,dir,seconds,output=ARGV;deadline=mono+Float(seconds)
 loop do
  ev=events(File.join(dir,'mission.json.events.jsonl'));state=ev.reverse.find{|v|v['event']=='state'};home=ev.find{|v|v['event']=='home_recorded'};last_start=ev.rindex{|v|v['event']=='action_started'};last_result=ev.rindex{|v|v['event']=='action_result'}
  log=File.file?(File.join(dir,'observer.log')) ? File.read(File.join(dir,'observer.log')) : ''
  selected=log.lines.reverse.find{|l|l.include?('Selected navigate EXECUTING goal UUID ')}
  okay=case predicate
  when 'observer-clock';log.include?('Clock capture started at ')
  when 'first-settling';home&&state&&%w[settling collecting_views].include?(state['state'])&&state['waypoint']==1&&state['heading']==0&&!ev.any?{|v|v['event']=='view_completed'}&&selected&&last_result&&last_start&&last_result>last_start
  when 'active-navigation';home&&state&&state['state']=='traveling'&&selected&&last_start&&(!last_result||last_start>last_result)&&ev[last_start]['action']=='navigate'
  when 'unreachable-started';home&&ev.any?{|v|v['event']=='action_started'&&v['action']=='navigate'&&v.dig('target','x')==1000.0}
  when 'mission-result';File.file?(File.join(dir,'mission.json'))&&%w[failed cancelled completed].include?(read_json(File.join(dir,'mission.json'))['status'])
  else;abort "Unknown predicate #{predicate}"
  end
  if okay
   write_new(output,stamp.merge(predicate:predicate,observed:true,last_state:state,last_event:ev.last,home:home,selected_goal_log:selected,last_action_started:last_start&&ev[last_start],last_action_result:last_result&&ev[last_result]));exit 0
  end
  if File.file?(File.join(dir,'mission.json'))&&predicate!='mission-result'
   write_new(output,stamp.merge(predicate:predicate,observed:false,reason:'mission_ended_before_precondition',mission:read_json(File.join(dir,'mission.json'))));exit 1
  end
  if mono>=deadline
   write_new(output,stamp.merge(predicate:predicate,observed:false,reason:'wall_timeout',last_state:state,last_event:ev.last));exit 1
  end
  sleep 0.05
 end
when 'manifest'
 dir,profile,identity,index,action,terminal,status,detector_record,depth_record=ARGV
 write_new(File.join(dir,'manifest.json'),stamp.merge(schema_version:1,kind:'predeclared_live_fault_candidate',profile:profile,source_identity:identity,smoke_start_index:Integer(index),expected_action:action,expected_terminal:terminal,expected_mission_status:status,minimum_zero_sim_sec:3.0,observer_duration_wall_sec:360.0,readiness_wall_timeout_sec:90.0,goal_wall_timeout_sec:profile=='F1' ? 10.0 : 60.0,spin_wall_timeout_sec:30.0,view_wall_timeout_sec:20.0,max_action_attempts:2,detector_process:read_json(detector_record),depth_process:depth_record&&File.file?(depth_record) ? read_json(depth_record):nil,acceptance_records_written:false,scope:'A completed orchestration is not acceptance. Strict observer contradictions/missing inputs and required recovery failures remain nonpassing.'))
when 'zero-guard'
 mission_path,guard_path,output=ARGV;m=read_json(mission_path);g=read_json(guard_path);start=last=0;last_arrival=nil;invalid=nonzero=gaps=0
 g.fetch('raw_odometry').each do |r|
  source=r.fetch('source_ns');next if source<m.fetch('end_sim_ns')
  age=r.fetch('arrival_sim_ns')-source
  valid=r.fetch('finite')&&r['frame']=='odom'&&%w[base_link base_footprint].include?(r['child_frame'])&&source>0&&age>=-100000000&&age<=500000000
  if !valid;invalid+=1;start=last=0;next;end
  next if source<=last
  if r.fetch('linear_speed')>0.02||r.fetch('angular_speed')>0.03;nonzero+=1;start=last=0;next;end
  if last>0&&source-last>300000000;gaps+=1;start=0;end
  start=source if start==0;last=source;last_arrival=r.fetch('arrival_wall_sec')
 end
 span=start>0 ? (last-start)*1e-9 : 0
 pass=g.fetch('no_output_resources_verified')&&g.fetch('clock_progressions')>=2&&g.fetch('clock_rewinds')==0&&span>=3.0&&last>0&&g.fetch('last_clock_ns')-last<=500000000&&last_arrival&&g.fetch('wall_duration_sec')-last_arrival<=1.0
 write_new(output,{schema_version:1,pass_fresh_continuous_zero_window:!!pass,mission_end_sim_ns:m.fetch('end_sim_ns'),zero_start_ns:start,zero_through_ns:last,continuous_zero_sim_sec:span,invalid_samples:invalid,earlier_nonzero_samples:nonzero,source_gaps:gaps,guard_overall_status:g.fetch('status'),guard_overall_status_is_not_relabelled:true,raw_guard_path:guard_path,raw_guard_sha256:Digest::SHA256.file(guard_path).hexdigest})
 exit(pass ? 0:1)
when 'assess'
 dir=ARGV.fetch(0);manifest=read_json(File.join(dir,'manifest.json'));m=read_json(File.join(dir,'mission.json'));o=read_json(File.join(dir,'observer.json'));ev=events(File.join(dir,'mission.json.events.jsonl'));checks={}
 checks['identity_matches']=m['source_identity']==manifest['source_identity']&&o['source_identity']==manifest['source_identity']
 checks['explicit_expected_mission_status']=m['status']==manifest['expected_mission_status']
 checks['incomplete_not_false_success']=m['status']!='completed'&&m['views_completed']<m['views_required']&&!m['home_navigation_action_succeeded']
 checks['mission_reported_cleanup']=m['stopped']&&m.fetch('cleanup').values.all?{|v|v==true}
 checks['independent_selected_action_and_stop']=o['pass_expected_action_and_stop']==true
 checks['observed_injection_precondition']=read_json(File.join(dir,'onset-condition.json'))['observed']==true
 profile=manifest.fetch('profile')
 expected_reason=case profile
 when 'F1';/\Aaction_navigate_(aborted|rejected|timeout|canceled)\z/
 when 'F2','F3';/\A(live_rgb_depth_calibration_detector|registered_camera_depth_contract|view_evidence_timeout)/
 when 'F5';/\Asimulation_clock_stalled\z/
 when 'F6';/\Ainvalid_or_uncertain_amcl_extreme_planar_variance\z/
 when 'F7-service';/\Acancel_service\z/
 when 'F7-sigint';/\ASIGINT_or_SIGTERM\z/
 else;abort 'Unknown profile'
 end
 checks['failure_reason_matches_declared_profile']=!!(m['reason'] =~ expected_reason)
 if %w[F2 F3].include?(profile)
  checks['first_missing_view_not_credited']=m['views_completed']==0
  timeline=File.readlines(File.join(dir,'injection.jsonl')).map{|l|JSON.parse(l)}
  checks['stop_and_continue_actually_recorded']=timeline.any?{|r|r['event']=='STOP_state_verified'}&&timeline.any?{|r|r['event']=='CONT_state_verified'}
  checks['target_process_restored']=read_json(File.join(dir,'restored-process.json'))['state']!='T'
  h=read_json(File.join(dir,'source-history.json'));rgb_last=h.dig('streams','rgb','last_source_ns').to_i;depth_last=h.dig('streams','depth','last_source_ns').to_i;processed_last=h.dig('streams','processed','last_source_ns').to_i
  if profile=='F2'
   checks['detector_loss_with_rgb_depth_continuing']=processed_last>0&&rgb_last-processed_last>=4000000000&&depth_last-processed_last>=4000000000
  else
   checks['depth_loss_with_rgb_continuing']=depth_last>0&&rgb_last-depth_last>=4000000000
   checks['source_tagged_unmatched_depth_observed']=h.fetch('rejection_records',[]).any?{|r|r.fetch('reason','').include?('depth')&&r.fetch('source_ns',0)-depth_last>=3000000000}
  end
 end
 if profile=='F5'
  clocks=o.fetch('raw_clock_progress');gaps=clocks.each_cons(2).map{|a,b|[b.fetch('arrival_wall_sec')-a.fetch('arrival_wall_sec'),b.fetch('arrival_sim_ns')-a.fetch('arrival_sim_ns')]}
  checks['actual_paused_clock_gap_observed']=gaps.any?{|wall,sim|wall>=5.5&&sim>=0&&sim<=200000000}
  checks['world_pause_and_unpause_acknowledged']=%w[pause.reply unpause.reply].all?{|n|File.read(File.join(dir,n)).match?(/^\s*data:\s*true\s*$/)}
 end
 if profile=='F6'
  f=read_json(File.join(dir,'localization-fixture.json'));checks['legitimate_uncertainty_injected']=f['status']=='fault_injected'&&f['messages_published']>0&&f['legitimate_amcl_publisher_verified']&&f['owned_publisher_released']
  checks['actual_source_rejection_correlated']=ev.any?{|r|r['event']=='amcl_rejected'&&r['reason']=='extreme_planar_variance'&&r.fetch('source_ns',0)>=f.fetch('first_injected_source_ns',0)&&r.fetch('source_ns',0)<=f.fetch('last_injected_source_ns',0)}
 end
 if profile=='F7-service';c=read_json(File.join(dir,'cancel-request.json'));checks['service_acknowledged']=c['exit_code']==0;end
 recovery_path=File.join(dir,'recovery','mission.json')
 if File.file?(recovery_path)
  r=read_json(recovery_path);checks['ordinary_recovery_completed']=r['status']=='completed'&&r['source_identity']==manifest['source_identity']&&r['views_completed']==8&&r['home_navigation_action_succeeded']&&r['home_epoch_valid']&&r['stopped']&&r.dig('return','action_result')=='success'&&r.dig('return','xy_error').is_a?(Numeric)&&r.dig('return','xy_error')>=0&&r.dig('return','xy_error')<=r['home_xy_tolerance_m']&&r.dig('return','yaw_error').is_a?(Numeric)&&r.dig('return','yaw_error')>=0&&r.dig('return','yaw_error')<=r['home_yaw_tolerance_rad']&&r.fetch('cleanup').values.all?{|v|v==true}
 else;checks['ordinary_recovery_completed']=false;end
 write_new(File.join(dir,'assessment.json'),{schema_version:1,kind:'candidate_evidence_review_not_acceptance',profile:profile,checks:checks,status:checks.values.all? ? 'READY_FOR_ROOT_REVIEW':'INCOMPLETE_OR_CONTRADICTED',acceptance_PASS_claimed:false,limitations:['No automatic acceptance record is created.','F1 rejection without observed EXECUTING remains observer UNVERIFIED; preserve worker rejection and independent zero evidence for root review.','F6 uncertainty is not a localization-jump/discontinuity test.','Positive-person stale-input localization is not established if the actual fault view contained only empty arrays.','F4 historical TF and obstacle/close-pair/full scenarios are outside this orchestrator.']})
 exit(checks.values.all? ? 0:1)
else
 abort "Unknown helper command #{mode}"
end
