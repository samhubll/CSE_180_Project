# Pure predicates for normalfull terminal-aware collector retirement only.
require_relative 'terminal-capture'
require 'json'
run='/synthetic-owned-default-full';cid='a'*64
m={'schema_version'=>1,'source_identity'=>cid,'mode'=>'full','status'=>'completed',
 'waypoints_required'=>74,'views_required'=>592,'start_sim_ns'=>100,'end_sim_ns'=>200,'stopped'=>true,
 'cleanup'=>{'worker_reaped'=>true,'nav2_parameters_restored'=>true}}
n={'source_context_identity'=>cid,'use_sim_time'=>true,'collection_completed'=>true,'interrupted'=>false,
 'fault'=>'','mission_result_path'=>run+'/mission.json','collector_protocol_version'=>2,'pass'=>true,
 'recording_checks_pass'=>true,'mission_status'=>'completed','mission_interval_covered'=>true,
 'stop_reason'=>'matching_mission_terminal_and_native_tail','first_source_ns'=>99,'last_source_ns'=>201}
c=n.merge('recorder_protocol_version'=>5,'recording_only_pass'=>true,'matching_mission_terminal_seen'=>true,
 'mission_terminal_status'=>'completed','recording_status'=>'complete_after_matching_terminal',
 'end_reason'=>'matching_new_mission_terminal_and_wall_tail','budget_exhausted'=>false,'dropped_by_reason'=>{},
 'profile'=>{'capture_empty_arrays'=>false})
cases=[
 ['matching native can finish before owner retires','native',0,m,n,true],
 ['matching positive-onlyCameraV5 can finish before owner retires','camera',0,m,c,true],
 ['no terminal cannot excuse premature native','native',0,nil,n,false],
 ['wrongCIDterminal refused','native',0,m.merge('source_identity'=>'b'*64),n,false],
 ['wrong fullmode refused','native',0,m.merge('mode'=>'smoke'),n,false],
 ['short route refused','native',0,m.merge('views_required'=>16),n,false],
 ['nonzero camera exit refused','camera',1,m,c,false],
 ['native missing fullinterval refused','native',0,m,n.merge('mission_interval_covered'=>false),false],
 ['native durationfinish is not terminalfinish','native',0,m,n.merge('stop_reason'=>'duration_wall_sec'),false],
 ['rawbag premature exit stays fatal','bag',0,m,n,false],
 ['history is not a terminal-aware criticalcollector','cohort',0,m,n,false],
 ['stale mission output path refused','camera',0,m,c.merge('mission_result_path'=>'/old/mission.json'),false],
 ['partial camera refused','camera',0,m,c.merge('collection_completed'=>false),false],
 ['camera drops refused','camera',0,m,c.merge('dropped_by_reason'=>{'missing_exact_source'=>1}),false],
 ['wrong positive-only profile refused','camera',0,m,c.merge('profile'=>{'capture_empty_arrays'=>true}),false],
 ['unclean terminal cannot excuse early exit','native',0,m.merge('cleanup'=>{'worker_reaped'=>true,'nav2_parameters_restored'=>false}),n,false]
]
rows=cases.map do |name,kind,code,mission,metadata,expected|
  observed=begin;FullTerminalCapture.valid!(kind,code,mission,metadata,run,cid);true;rescue StandardError;false;end
  raise 'FAIL '+name unless observed==expected
  {name:name,expected:expected,actual:observed,passed:true}
end
out={scope:'Synthetic normalfull terminal predicate only; no process/ROS/mission execution',passed:rows.size,
 checks:rows,actual35wallretirement_runtime_UNRUN:true,history1800completion_is_not_in_critical_job_list:true}
File.write(File.join(__dir__,'terminal-capture-self-test.json'),JSON.pretty_generate(out)+"\n");puts JSON.generate(out)
