# Synthetic file/metadata checks only; never loads capture main or live data.
require 'tmpdir'
source = File.join(__dir__,'capture.rb')
eval(File.read(source).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,source)
checks=[]
check=lambda{|name,&b|raise 'FAIL '+name unless b.call;checks<<name}
reject=lambda do |name,&b|
  failed=false;begin;b.call;rescue StandardError;failed=true;end
  check.call(name){failed}
end
cid='a'*64
env={'source_identity'=>cid,'use_sim_time'=>true,'collection_completed'=>true,'interrupted'=>false,
  'a4_contract_pass'=>true,'a4_metrics'=>%w[amcl_verified camera_contract clock_progression map_verified simulated_time tf_chain].to_h{|k|[k,true]},
  'thresholds_consistent'=>true,'clock_rewinds'=>0,'clock_progressions'=>5,'first_clock_ns'=>1,'last_clock_ns'=>100,
  'tf_chain'=>{'map_from_odom'=>{'available'=>true,'finite'=>true}},'pass'=>false,'b3_motion_source_contract_pass'=>false}
check.call('actualA4health may coexist with honest stationary overall/B3 false'){IndependentFullDefault.environment!(env,cid)}
{'source_identity'=>'b'*64,'use_sim_time'=>false,'collection_completed'=>false,'interrupted'=>true,
 'a4_contract_pass'=>false,'clock_rewinds'=>1,'clock_progressions'=>0,'thresholds_consistent'=>false,'tf_chain'=>{}}.each do |k,v|
  reject.call('bad environment '+k){IndependentFullDefault.environment!(env.merge(k=>v),cid)}
end
stop={'source_context_identity'=>cid,'pass'=>true,'use_sim_time'=>true,'collection_completed'=>true,
 'interrupted'=>false,'last_clock_ns'=>4_500_000_000,'samples'=>(1..17).map{|i|{'valid'=>true,'source_ns'=>i*250_000_000,
 'linear_velocity_xyz'=>[0,0,0],'angular_velocity_xyz'=>[0,0,0]}}}
check.call('fresh stopped smallclock accepted independently of historicNWlargeclock'){IndependentFullDefault.stop!(stop,cid)}
reject.call('old or foreign epoch source identity refused'){IndependentFullDefault.stop!(stop.merge('source_context_identity'=>'b'*64),cid)}
bad=Marshal.load(Marshal.dump(stop));bad['samples'][3]['source_ns']=bad['samples'][2]['source_ns']
reject.call('repeated stopped source refused'){IndependentFullDefault.stop!(bad,cid)}
bad=Marshal.load(Marshal.dump(stop));bad['samples'][3]['linear_velocity_xyz'][0]=0.021
reject.call('moving receipt refused'){IndependentFullDefault.stop!(bad,cid)}
reject.call('partial stopped receipt refused'){IndependentFullDefault.stop!(stop.merge('interrupted'=>true),cid)}
reject.call('future stopped source refused'){IndependentFullDefault.stop!(stop.merge('last_clock_ns'=>2),cid)}
params=IndependentFullDefault::PARAMS
receipt={'source_identity'=>cid,'all_seven_restored'=>true,'checks'=>params.to_h{|k,v|[k,{'matches'=>true,'actual'=>v,'expected'=>v}]}}
dump={'controller_server'=>{'ros__parameters'=>params}}
check.call('actual seven source defaults match currentreadback'){IndependentFullDefault.parameters!(receipt,dump,cid)}
reject.call('oldNW failure cannot be called restored'){IndependentFullDefault.parameters!(receipt.merge('all_seven_restored'=>false),dump,cid)}
bad=Marshal.load(Marshal.dump(receipt));bad['checks'].delete(params.keys.first)
reject.call('six parameters cannot stand in for seven'){IndependentFullDefault.parameters!(bad,dump,cid)}
bad={'controller_server'=>{'ros__parameters'=>params.merge(params.keys.first=>0.4)}}
reject.call('unrestored current dump refused'){IndependentFullDefault.parameters!(receipt,bad,cid)}
f=JSON.parse(File.read(File.join(__dir__,'../freeze.depth10.DRAFT-NOT-READY.json')))
reject.call('unapproved FULL freeze refuses before current runtime or batchread'){reviewed_independent_default_context!(f,cid,IndependentFullDefault::WORLD+'/detector-owner')}
reject.call('foreign historical BASIC batch cannot be current'){IndependentFullDefault.batch!('/synthetic-old-basic',cid,nil)}
reject.call('future currentBASIC remains blocked without actual protocol'){IndependentFullDefault.batch!('/tmp/cse180-validation/20261203-depth10-current-basic-batch-01',cid,nil)}
old=FreshRuntime::HISTORICAL
nw={'production_parent_source_identity'=>old,'validation_only'=>true,'source_identity'=>'b'*64,'status'=>'failed','end_sim_ns'=>2,'cleanup'=>{'nav2_parameters_restored'=>false}}
check.call('historical failedNW retained under its actual historicalCID'){FreshRuntime.historical_nw!(nw,cid)}
reject.call('historicalNW maynot be relabelled current'){FreshRuntime.historical_nw!(nw.merge('production_parent_source_identity'=>cid),cid)}
reject.call('old failedrestoration maynot be rewritten true'){FreshRuntime.historical_nw!(nw.merge('cleanup'=>{'nav2_parameters_restored'=>true}),cid)}
reject.call('historicalCID cannot be current candidate'){FreshRuntime.historical_nw!(nw,old)}
out={scope:'Synthetic fullDEFAULT prerequisite checks only; no livefiles/ROS/SQL/control/driver launch',
  passed:checks.size,checks:checks,full_mission_PASS_claimed:false,E7_PASS_claimed:false}
File.write(File.join(__dir__,'default-context-self-test.json'),JSON.pretty_generate(out)+"\n")
puts JSON.generate(out)
