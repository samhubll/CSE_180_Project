# Synthetic binding tests only. No ROS, world queries, process control or IDs approved.
require 'json';require_relative 'bindings'
catalog=JSON.parse(File.read('/tmp/cse180-e7-private-fixtures-20261202/private-catalog.json'));truth=catalog['scenarios'].find{|x|x['id']=='e7-north-female'}['truth'].first
r={'production_parent_source_identity'=>Stop53Binding::PARENT,'variant_source_identity'=>Stop53Binding::VARIANT,'smoke_start_index'=>52,'global_stop'=>53,'source_xy_gate_m'=>0.05,'actual_fixture_native_id'=>991,'acceptance_claimed'=>false,'E7_pass_claimed'=>false}
f={'scenario_id'=>'e7-north-female','operation'=>'--spawn','exit_code'=>0,'native_pose_verification_passed'=>true,'plan'=>{'expected_added'=>[truth],'template'=>{'sha256'=>'70a3a24f3b80f6bbd780a05a5a2c10d974e2928bbc50427bb54fcbb000b05222'},'placement_tolerance_m'=>0.01,'yaw_tolerance_rad'=>0.01}}
rows=[{'name'=>Stop53Binding::NAME,'id'=>991,'position'=>truth.slice('x','y','z'),'orientation'=>{'z'=>Math.sin(truth['yaw']/2),'w'=>Math.cos(truth['yaw']/2)}}]
copy=lambda{|x|JSON.parse(JSON.generate(x))};cases=[]
check=lambda{|name,want,&block|got=begin;block.call;true;rescue StandardError;false;end;raise 'FAILED '+name unless got==want;cases<<{name:name,expected:want,actual:got,passed:true}}
check.call('exactD4 currentparent index52 onefemale accepted',true){Stop53Binding.fixture!(f,rows,r)}
[17,37,74].each{|idx|check.call('other route index refused '+idx.to_s,false){Stop53Binding.contract!(r.merge('smoke_start_index'=>idx))}}
check.call('historicala956 parent refused',false){Stop53Binding.contract!(r.merge('production_parent_source_identity'=>'a956'))}
check.call('oldprivatevariant refused',false){Stop53Binding.contract!(r.merge('variant_source_identity'=>'5f9038d2'))}
check.call('loosenedsourceXYgate refused',false){Stop53Binding.contract!(r.merge('source_xy_gate_m'=>0.25))}
check.call('pairnativeIDs readiness key refused',false){Stop53Binding.contract!(r.merge('actual_fixture_native_ids'=>[991,992]))}
check.call('futureactualID missing refused',false){Stop53Binding.contract!(r.merge('actual_fixture_native_id'=>nil))}
check.call('globalE7pass refused',false){Stop53Binding.contract!(r.merge('E7_pass_claimed'=>true))}
check.call('productionacceptanceclaim refused',false){Stop53Binding.contract!(r.merge('acceptance_claimed'=>true))}
check.call('actualpairscenario refused',false){x=copy.call(f);x['scenario_id']='close-pair-frontal-separated-v2';Stop53Binding.fixture!(x,rows,r)}
check.call('twoexpectedbodies refused',false){x=copy.call(f);x['plan']['expected_added']<<copy.call(truth);Stop53Binding.fixture!(x,rows,r)}
check.call('wrongmaletemplate refused',false){x=copy.call(f);x['plan']['template']['sha256']='c2da242d';Stop53Binding.fixture!(x,rows,r)}
check.call('actualwrongnativeID refused',false){x=copy.call(rows);x[0]['id']=992;Stop53Binding.fixture!(f,x,r)}
check.call('movedfixturecatalogpose refused',false){x=copy.call(f);x['plan']['expected_added'][0]['x']+=0.05;Stop53Binding.fixture!(x,rows,r)}
check.call('nativeposeoutsideoriginaltolerance refused',false){x=copy.call(rows);x[0]['position']['x']+=0.02;Stop53Binding.fixture!(f,x,r)}
check.call('pairfixtureleftinworld refused',false){Stop53Binding.fixture!(f,rows+[{'name'=>'e7_close_pair_v2_a_20261202'}],r)}
check.call('loosenedfixtureplacementtolerance refused',false){x=copy.call(f);x['plan']['placement_tolerance_m']=0.1;Stop53Binding.fixture!(x,rows,r)}
check.call('temporaryobstacleleftinworld refused',false){Stop53Binding.fixture!(f,rows+[{'name'=>'Validation temporary transit barrier'}],r)}
puts JSON.pretty_generate({scope:'Pure synthetic source/route/singlefemale readiness only; syntheticID991 is never a planned actualID',checks_passed:cases.size,checks:cases,live_api_called:false,actual_fixture_id_approved:false,launch_approved:false,E7_pass_claimed:false})
