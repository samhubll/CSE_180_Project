# Pure controller snapshot/odometry metadata fixtures; no runtime or ROS.
source=File.join(__dir__,'capture.rb')
eval(File.read(source).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,source)
checks=[];check=lambda{|name,&b|raise 'FAIL '+name unless b.call;checks<<name}
reject=lambda{|name,&b|failed=false;begin;b.call;rescue StandardError;failed=true;end;check.call(name){failed}}
cid='a'*64
mission={'source_identity'=>cid,'mode'=>'full','status'=>'completed','end_sim_ns'=>1_000_000_000,
 'cleanup'=>{'nav2_parameters_restored'=>true}}
values=IndependentFullDefault::PARAMS
event={'event'=>'nav2_parameters_snapshotted'}
FullPostTerminal::FIELDS.each{|name,field|event[field]=values[name]}
dump={'controller_server'=>{'ros__parameters'=>values}}
hashes={mission:'1'*64,events:'2'*64,dump:'3'*64,command_exit:0}
good=FullPostTerminal.restoration(mission,[event],dump,cid,hashes)
check.call('allseven actual values compared with originalruntime snapshot'){good[:all_seven_restored]&&good[:checks].size==7}
check.call('missioneventsandactualdump hashes retained'){good[:mission_sha256]=='1'*64&&good[:events_sha256]=='2'*64&&good[:dump_sha256]=='3'*64}
bad={'controller_server'=>{'ros__parameters'=>values.merge('general_goal_checker.xy_goal_tolerance'=>0.4)}}
check.call('mission cleanuptrue cannot override mismatched actual readback'){!FullPostTerminal.restoration(mission,[event],bad,cid,hashes)[:all_seven_restored]}
reject.call('no original runtime snapshot refused'){FullPostTerminal.restoration(mission,[],dump,cid,hashes)}
bad_event=event.dup;bad_event.delete('goal_angle_enabled')
reject.call('six original fields refused'){FullPostTerminal.restoration(mission,[bad_event],dump,cid,hashes)}
reject.call('foreign fullmission identity refused'){FullPostTerminal.restoration(mission.merge('source_identity'=>'b'*64),[event],dump,cid,hashes)}
bad_event=event.merge('xy_tolerance'=>nil)
reject.call('nil original field refused'){FullPostTerminal.restoration(mission,[bad_event],dump,cid,hashes)}
stop={'source_context_identity'=>cid,'pass'=>true,'use_sim_time'=>true,'collection_completed'=>true,
 'interrupted'=>false,'last_clock_ns'=>6_000_000_000,'planned_collection_wall_sec'=>10.0,'collection_wall_sec'=>10.001,
 'samples'=>(1..17).map{|i|{'valid'=>true,'source_ns'=>1_000_000_000+i*250_000_000,
 'linear_velocity_xyz'=>[0,0,0],'angular_velocity_xyz'=>[0,0,0]}}}
check.call('actual10wall stopped span after terminal accepted'){FullPostTerminal.stopped!(stop,mission,cid)}
reject.call('preterminal stopped samples refused'){FullPostTerminal.stopped!(stop,mission.merge('end_sim_ns'=>2_000_000_000),cid)}
reject.call('shortwall observation refused'){FullPostTerminal.stopped!(stop.merge('collection_wall_sec'=>9.9),mission,cid)}
reject.call('wrong plannedwall observation refused'){FullPostTerminal.stopped!(stop.merge('planned_collection_wall_sec'=>3.0),mission,cid)}
reject.call('partial stopped observation refused'){FullPostTerminal.stopped!(stop.merge('interrupted'=>true),mission,cid)}
out={scope:'Pure exactreadback/stoppedpostterminal metadata only; no ROS/process/fullmission',passed:checks.size,checks:checks}
File.write(File.join(__dir__,'postterminal-self-test.json'),JSON.pretty_generate(out)+"\n");puts JSON.generate(out)
