require_relative 'terminal-capture'
require 'json'
run='/synthetic-new-owned-run';v='v'*64;p='p'*64
h={'status'=>'completed','source_identity'=>v,'production_parent_source_identity'=>p,'validation_only'=>true,'acceptance_pass_claimed'=>false,'start_sim_ns'=>100,'end_sim_ns'=>200,'stopped'=>true,'cleanup'=>{'worker_reaped'=>true,'nav2_parameters_restored'=>true}}
m={'source_context_identity'=>v,'use_sim_time'=>true,'collection_completed'=>true,'interrupted'=>false,'fault'=>'','mission_result_path'=>run+'/hold.json','collector_protocol_version'=>2,'pass'=>true,'recording_checks_pass'=>true,'mission_status'=>'completed','mission_interval_covered'=>true,'stop_reason'=>'matching_mission_terminal_and_native_tail','first_source_ns'=>99,'last_source_ns'=>201}
c=m.merge('recorder_protocol_version'=>5,'recording_only_pass'=>true,'matching_mission_terminal_seen'=>true,'mission_terminal_status'=>'completed','recording_status'=>'complete_after_matching_terminal','end_reason'=>'matching_new_mission_terminal_and_wall_tail','budget_exhausted'=>false,'dropped_by_reason'=>{},'profile'=>{'capture_empty_arrays'=>true})
cases=[['matching native completion before hold retirement','native',0,h,m,true],['matching CameraV5 completion before hold retirement','camera',0,h,c,true],['missing terminal is premature','native',0,nil,m,false],['stale/wrong hold identity refused','native',0,h.merge('source_identity'=>'old'),m,false],['nonzero capture remains failure','camera',1,h,c,false],['capture lacks independently matched terminal','native',0,h,m.merge('mission_interval_covered'=>false),false],['raw recorder premature exit never terminal-aware','recorder',0,h,m,false],['capture from previous run path refused','camera',0,h,c.merge('mission_result_path'=>'/old/hold.json'),false]]
rows=cases.map do|name,kind,code,hold,meta,expected|
 actual=begin;TerminalCapture.valid!(kind,code,hold,meta,run,v,p);true;rescue StandardError;false;end
 raise 'FAILED '+name unless actual==expected
 {name:name,expected:expected,actual:actual,passed:true}
end
puts JSON.pretty_generate({scope:'Pure synthetic predicate only; no processes/ROS/Gazebo/clock/mission PASS',checks_passed:rows.size,checks:rows,bounded_hold_wait_and_required_stop_restore_preserved_in_driver:true})
