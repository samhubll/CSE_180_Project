# Static sources and CLOSED qualifier metadata only. No active BASIC/newworld IO.
require 'json';require 'digest';require 'yaml'
b=File.expand_path(__dir__);p=b+'/runner/capture.rb'
eval(File.read(p).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,p)
f=read_json(b+'/freeze.depth10.DRAFT-NOT-READY.json');checks=[]
check=lambda{|name,ok|raise 'FAIL '+name unless ok;checks<<{name:name,passed:true}}
id='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
build,actual=reviewed_build_identity!(f)
check.call('actual sixcode receipt with saved originals, no syntheticdrivercode',actual==id&&build=='/tmp/cse180-depth10-current-build-receipt-view-20261203')
check.call('current source and installed compiledSearch marker',current_identity==id&&contains_bytes(WORKSPACE+'/install/search/lib/search/search',id))
smokes=reviewed_smokes!(f,id,f['completed_smoke_runs'].first['path'])
q=reviewed_qualification_binding!(f,id,smokes)
check.call('TWO CLOSED current qualifiers independently sealed and checked',q[:actual_current_qualifiers]==2&&q[:artifacts].size==16)
roles=read_json(b+'/runner/freeze-input-paths.json')
check.call('all13 staticroles remain unchanged',roles.size==13&&roles.all?{|key,path|checksum(path)==f['localization_description_freeze']['artifact_sha256'][key]})
check.call('unchanged74/592route header',f['route_waypoints']==74&&f['route_views']==592&&checksum(PROJECT+'/search/include/search/coverage_plan.hpp')==ROUTE_SHA)
manual=%w[source_frozen world_fixture_state_reviewed_by_root default_world_reviewed_by_root combined_fixture_visibility_reviewed_by_root legitimate_second_start_reviewed_by_root person_truth_stays_validation_only goal_checker_runtime_reviewed_by_root]
inner=%w[initializer_source_ELF_pair_reviewed_by_root current_world_startup_complete_reviewed_by_root current_world_RSP_description_reviewed_by_root]
c=f['independent_default_context']
check.call('all16 FULLmanual flags remainfalse',manual.all?{|k|f[k]==false}&&inner.all?{|k|f['localization_description_freeze'][k]==false}&&IndependentFullDefault::FLAGS.all?{|k|c[k]==false})
check.call('freshworld and actualretry remain unbound; originalfailure explicit',c['fresh_runtime_review'].nil?&&c['post_BASIC_current_controller_dump'].nil?&&c['actual_BASIC_batch_current_status'].start_with?('CLOSED_ORIGINAL_BATCH_EXIT1_')&&c.dig('current_fault_lineage','retry_actual_outcome').start_with?('PENDING_'))
begin;reviewed_independent_default_context!(f,id,c['detector_owner']);raise 'Unexpectedapproved';rescue RuntimeError=>e;check.call('unapproved FULL refuses BEFORE retry/newworld reads',e.message.include?('review remains pending'));end
check.call('new world and batch names exact, historicalsource separate',IndependentFullDefault::WORLD=='/tmp/cse180-validation/20261203-depth10-fresh-world-01'&&c['actual_BASIC_batch_directory']=='/tmp/cse180-validation/20261203-depth10-current-basic-batch-01'&&c['historical_parent_source_identity']==FreshRuntime::HISTORICAL&&FreshRuntime::HISTORICAL!=id)
protocol=read_json(IndependentFullDefault.pin!(c['actual_BASIC_protocol_review']))
check.call('actual PREDECLARED index4 protocol pinned, no case result inferred',protocol['smoke_start_index']==4&&protocol['source_identity']==id&&protocol['frozen_prospective_plan_index0_is_not_actual_protocol']==true)
source=File.read(p);parent=File.read('/tmp/cse180-full-default-independent-v13-a956-20261203/runner/capture.rb')
start="  start.call('bag'";finish="  while jobs['mission'].alive?"
extra="  wait_for.call(30, 'actual current Search depth10 startup configuration') do\n    log = mission_path + '.mission.log'\n    File.file?(log) && File.read(log).include?('usable depth=0.3..10.0m')\n  end\n"
check.call('five mainrecorders/fullmission commandblock unchanged apart from read-only startup depthgate',source[source.index(start)...source.index(finish)].sub(extra,'')==parent[parent.index(start)...parent.index(finish)])
%w[history-close.rb description-guards.rb postterminal-checks.rb terminal-capture.rb bag-qos.yaml compression-profile.json].each do |name|
 check.call('unchanged strict helper '+name,checksum(b+'/runner/'+name)==checksum('/tmp/cse180-full-default-independent-v13-a956-20261203/runner/'+name))
end
check.call('normal14topic/1800history/6h and positive-only camera unchanged',TOPICS.size==14&&TOPICS.uniq.size==14&&COHORT_WALL==1800.0&&MAX_WALL==21600.0&&source.include?("'capture_empty_arrays:=false'")&&source.include?("'maximum_images:=10000'"))
check.call('actualdepth10 startup and postterminal7/10wall gates mandatory',source.include?("check.call('actual_effective_depth10_startup')")&&source.include?("check.call('actual_post_terminal_seven_parameter_readback')")&&source.include?("check.call('actual_post_terminal_ten_wall_stopped_odometry')"))
basic=File.read(b+'/runner/current-basic-case.rb')
check.call('currentBASIC retains all critical old strict predicates',%w[actual_fault_incomplete_and_strict_observer_assessment actual_eight_view_recorded_home_recovery both_actual_seven_parameter_restorations both_full_recording_scopes_closed_and_metadata_valid eight_owned_process_PID_receipts_absent].all?{|key|basic.include?(key)}&&basic.include?("'source_identity']==cid")&&basic.include?("'usable depth=0.3..10.0m'"))
check.call('originalexit1 subset plus NEW closedretry0 enforced; actualindex preserved',File.read(b+'/runner/default-context.rb').include?("CurrentFaultLineage.owner!(directory+'-driver-owner',1)")&&File.read(b+'/runner/default-context.rb').include?('CurrentFaultLineage.retry!(lineage,identity)')&&File.read(b+'/runner/default-context.rb').include?("manifest['smoke_start_index']==index"))
check.call('acceptance/scoringcatalog unchanged and DEFAULT-only',checksum(PROJECT+'/docs/scenarios.json')==f['scenario_catalog_sha256']&&f['scenario_id']=='default-world')
check.call('scorer sourceELF and .5m twoimage criteria unchanged',checksum(f['scorer_static']['binary'])==f['scorer_static']['binary_sha256']&&checksum(f['scorer_static']['source'])==f['scorer_static']['source_sha256']&&read_json(PROJECT+'/docs/scenarios.json').dig('criteria','max_horizontal_error_m')==0.5)
tests={'base'=>read_json(b+'/inherited-self-test.log')['passed'],'raw14'=>read_json(b+'/raw14-self-test.log')['checks_passed'],'metadata'=>read_json(b+'/runner/v8-metadata-self-test.json')['checks_passed'],'description'=>read_json(b+'/description-self-test.log')['passed'],'history_camera'=>read_json(b+'/history-camera-self-test.log')['checks'],'context'=>read_json(b+'/runner/default-context-self-test.json')['passed'],'postterminal'=>read_json(b+'/runner/postterminal-self-test.json')['passed'],'terminal'=>read_json(b+'/runner/terminal-capture-self-test.json')['passed']}
check.call('all inherited and narrow updated pure suites pass',tests=={'base'=>68,'raw14'=>9,'metadata'=>11,'description'=>30,'history_camera'=>18,'context'=>27,'postterminal'=>12,'terminal'=>16})
File.write(b+'/static-checks.json',JSON.pretty_generate({scope:'Static source/actualsavedbuild/CLOSEDqualifiers only; Only original CLOSED BASIC metadata read; future/active retry and freshworld NEVER read',checks_passed:checks.size,checks:checks,pure_suites:tests,current_qualifiers_verified:2,all16_FULL_manual_flags_false:true,original_closed_BASIC_metadata_read:true,active_retry_results_read:false,futureworld_read_or_created:false,ROS_build_Git_called:false,full_driver_ready:false,E7_PASS_claimed:false,final_acceptance_PASS_claimed:false})+"\n")
puts JSON.generate({checks:checks.size,pure_suites:tests,qualifiers:2,all16_FULL_flagsfalse:true,ready:false})
