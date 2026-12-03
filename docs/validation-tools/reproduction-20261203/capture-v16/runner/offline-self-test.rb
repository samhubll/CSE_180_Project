#!/usr/bin/env ruby
# Exercises validation helpers only. Never loads the launch/preflight section.
require 'tmpdir'
source = File.join(__dir__, 'capture.rb')
prefix = File.read(source).split('# Do not run this template until', 2).first
eval(prefix, TOPLEVEL_BINDING, source)
passed = 0
check = lambda do |name, &block|
  raise "FAIL: #{name}" unless block.call
  passed += 1
end
reject = lambda do |name, &block|
  rejected = false
  begin
    block.call
  rescue StandardError
    rejected = true
  end
  check.call(name) { rejected }
end
identity = 'a' * 64
good = {
  'schema_version' => 1, 'source_identity' => identity, 'mode' => 'smoke', 'status' => 'completed',
  'waypoints_required' => 2, 'views_required' => 16, 'views_completed' => 16,
  'home_recorded' => true, 'home_epoch_valid' => true, 'home_navigation_action_succeeded' => true,
  'stopped' => true, 'cleanup' => {'cancellation_responses_received' => true,
    'worker_reaped' => true, 'nav2_parameters_restored' => true},
  'return' => {'xy_error' => 0.1, 'yaw_error' => 0.04},
  'home_xy_tolerance_m' => 0.25, 'home_yaw_tolerance_rad' => 0.1
}
check.call('completed matching smoke accepted') { completed_mission!(good, identity, 'smoke', 2, 16); true }
reject.call('wrong CID refused') { completed_mission!(good, 'b' * 64, 'smoke', 2, 16) }
reject.call('smoke cannot count as full') { completed_mission!(good, identity, 'full', 74, 592) }
%w[status views_completed home_epoch_valid stopped].each do |key|
  bad = Marshal.load(Marshal.dump(good)); bad[key] = key == 'status' ? 'failed' : key == 'views_completed' ? 15 : false
  reject.call("#{key} failure refused") { completed_mission!(bad, identity, 'smoke', 2, 16) }
end
bad = Marshal.load(Marshal.dump(good)); bad['cleanup']['worker_reaped'] = false
reject.call('unreaped worker refused') { completed_mission!(bad, identity, 'smoke', 2, 16) }
bad = Marshal.load(Marshal.dump(good)); bad['home_yaw_tolerance_rad'] = 0.2
reject.call('loosened home gate refused') { completed_mission!(bad, identity, 'smoke', 2, 16) }
bad = Marshal.load(Marshal.dump(good)); bad['return']['xy_error'] = Float::NAN
reject.call('nonfinite home error refused') { completed_mission!(bad, identity, 'smoke', 2, 16) }
Dir.mktmpdir('full-capture-offline-') do |directory|
  path = File.join(directory, 'binary')
  File.binwrite(path, 'x' * 65_530 + identity + 'z')
  check.call('compiled marker straddling read boundary found') { contains_bytes(path, identity) }
  check.call('absent compiled marker refused') { !contains_bytes(path, 'b' * 64) }
  rows = File.join(directory, 'native.jsonl')
  File.write(rows, "{\"arrival_clock_ns\":123}\n{\"arrival_clock_ns\":")
  check.call('in-flight native last line skipped') { latest_native_clock(rows) == 123 }
  token = process_token(Process.pid)
  check.call('self PID/start token verified') { verified_alive(token) }
  check.call('reused PID wrong start refused') { !verified_alive(token.merge(start: '0')) }
end
%w[home_recorded home_epoch_valid home_navigation_action_succeeded stopped].each do |key|
  bad = Marshal.load(Marshal.dump(good)); bad[key] = 'true'
  reject.call("string truth #{key} refused") { completed_mission!(bad, identity, 'smoke', 2, 16) }
end
Dir.mktmpdir('full-capture-v4-offline-') do |directory|
  first = File.join(directory, 'first.json'); second = File.join(directory, 'second.json')
  File.write(first, JSON.generate(good.merge('synthetic_offline_instance' => 1)))
  File.write(second, JSON.generate(good.merge('synthetic_offline_instance' => 2)))
  pair = {'completed_smoke_runs' => [{'path'=>first,'sha256'=>checksum(first)}, {'path'=>second,'sha256'=>checksum(second)}]}
  check.call('two distinct sameCID smokes accepted') { reviewed_smokes!(pair, identity, first).size == 2 }
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'].pop
  reject.call('one smoke cannot freeze') { reviewed_smokes!(bad, identity, first) }
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'][1] = bad['completed_smoke_runs'][0]
  reject.call('reused smoke path refused') { reviewed_smokes!(bad, identity, first) }
  copied = File.join(directory, 'copy.json'); File.write(copied, File.read(first))
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'][1] = {'path'=>copied,'sha256'=>checksum(copied)}
  reject.call('copied identical evidence refused') { reviewed_smokes!(bad, identity, first) }
  linked = File.join(directory, 'linked.json'); File.symlink(first, linked)
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'][1] = {'path'=>linked,'sha256'=>checksum(linked)}
  reject.call('symlink aliases same evidence refused') { reviewed_smokes!(bad, identity, first) }
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'][1]['sha256'] = 'b'*64
  reject.call('changed smoke hash refused') { reviewed_smokes!(bad, identity, first) }
  reject.call('primary not declared refused') { reviewed_smokes!(pair, identity, copied) }
  File.write(second, JSON.generate(good.merge('source_identity'=>'b'*64)))
  bad = Marshal.load(Marshal.dump(pair)); bad['completed_smoke_runs'][1]['sha256']=checksum(second)
  reject.call('second smoke wrongCID refused') { reviewed_smokes!(bad, identity, first) }
  File.write(second, JSON.generate(good.merge('home_navigation_action_succeeded'=>false)))
  bad['completed_smoke_runs'][1]['sha256']=checksum(second)
  reject.call('second smoke home failure refused') { reviewed_smokes!(bad, identity, first) }
  catalog = File.join(directory, 'catalog.json')
  File.write(catalog, JSON.generate({'validation_protocol_version'=>2, 'scenarios'=>[{'id'=>'default-world'},{'id'=>'added-combined-second-start'}]}))
  default = {'scenario_id'=>'default-world','scenario_catalog_version'=>2,'scenario_catalog_sha256'=>checksum(catalog),
             'world_fixture_state_reviewed_by_root'=>true,'default_world_reviewed_by_root'=>true}
  check.call('reviewed default context accepted') { reviewed_scenario!(default, catalog)=='default-world' }
  bad=default.merge('world_fixture_state_reviewed_by_root'=>false)
  reject.call('unreviewed world refused') { reviewed_scenario!(bad, catalog) }
  bad=default.merge('scenario_id'=>'added-ordinary')
  reject.call('archived standalone scenario refused') { reviewed_scenario!(bad, catalog) }
  combined=default.merge('scenario_id'=>'added-combined-second-start','default_world_reviewed_by_root'=>false,
    'combined_fixture_visibility_reviewed_by_root'=>true,'legitimate_second_start_reviewed_by_root'=>true)
  reject.call('combined scenario refused by independent DEFAULT-only plan') { reviewed_scenario!(combined, catalog) }
  %w[combined_fixture_visibility_reviewed_by_root legitimate_second_start_reviewed_by_root].each do |key|
    reject.call("combined missing #{key} refused") { reviewed_scenario!(combined.merge(key=>false), catalog) }
  end
  reject.call('changed scenario catalog refused') { reviewed_scenario!(default.merge('scenario_catalog_sha256'=>'b'*64), catalog) }
end
v4={'future_rgb_deferred_received'=>1,'future_rgb_decisions'=>{'promoted_in_order'=>1},'future_rgb_outcomes_accounted'=>true,
    'future_rgb_pending_at_finish'=>0,'future_rgb_retained_after_finalization'=>0,
    'rgb_shared_high_water_frames'=>160,'rgb_shared_high_water_bytes'=>67108864}
check.call('accounted v4 promotion accepted') { camera_v4_accounting!(v4); true }
reject.call('future pending refuses capture') { camera_v4_accounting!(v4.merge('future_rgb_pending_at_finish'=>1)) }
reject.call('future retained refuses capture') { camera_v4_accounting!(v4.merge('future_rgb_retained_after_finalization'=>1)) }
reject.call('future outcome mismatch refused') { camera_v4_accounting!(v4.merge('future_rgb_deferred_received'=>2)) }
reject.call('future outcome string refused') { camera_v4_accounting!(v4.merge('future_rgb_decisions'=>{'promoted_in_order'=>'1'})) }
reject.call('future unaccounted flag refused') { camera_v4_accounting!(v4.merge('future_rgb_outcomes_accounted'=>false)) }
reject.call('shared frame cap exceeded refused') { camera_v4_accounting!(v4.merge('rgb_shared_high_water_frames'=>161)) }
reject.call('shared byte cap exceeded refused') { camera_v4_accounting!(v4.merge('rgb_shared_high_water_bytes'=>67108865)) }
Dir.mktmpdir("full-capture-build-offline-") do |dir|
  paths=%w[project-build.exit package-tests.exit candidate-source-identity.txt command-results.json derivation.json build.log package-tests.log search-tests.log detector-tests.log]
  File.write(dir+'/project-build.exit',"0\n");File.write(dir+'/package-tests.exit',"0\n");File.write(dir+'/candidate-source-identity.txt',identity+"\n")
  File.write(dir+'/build.log','synthetic savedbuild');File.write(dir+'/package-tests.log','synthetic savedtests')
  File.write(dir+'/search-tests.log','Summary: 218 tests, 0 errors, 0 failures, 0 skipped')
  File.write(dir+'/detector-tests.log','Summary: 3 tests, 0 errors, 0 failures, 1 skipped')
  File.write(dir+'/command-results.json',JSON.generate(%w[build env test search detector install].to_h{|k|[k,0]}.merge('source_identity_unchanged'=>true)))
  File.write(dir+'/derivation.json',JSON.generate({'source_identity'=>identity,'saved_build_receipt'=>dir+'/project-build.exit','saved_tests_receipt'=>dir+'/package-tests.exit','copied_logs'=>{'build.log'=>dir+'/build.log','package-tests.log'=>dir+'/package-tests.log'}}))
  freeze={'build_run'=>dir,'production_identity'=>identity,'build_receipt_mode'=>'actual_same_source_saved_build_tests_plus_new_readers'}
  repin=lambda{freeze['build_receipt_files']=paths.map{|name|{'path'=>dir+'/'+name,'sha256'=>checksum(dir+'/'+name)}}};repin.call
  check.call('explicit actual-layout matching completed build accepted'){reviewed_build_identity!(freeze)==[dir,identity]}
  reject.call('relative build path refused'){reviewed_build_identity!(freeze.merge('build_run'=>'relative'))}
  reject.call('wrong build CID refused'){reviewed_build_identity!(freeze.merge('production_identity'=>'b'*64))}
  File.write(dir+'/project-build.exit',"1\n");repin.call
  reject.call('actual failed build refused'){reviewed_build_identity!(freeze)}
  File.write(dir+'/project-build.exit',"0\n");File.write(dir+'/package-tests.exit',"1\n");repin.call
  reject.call('actual failed package tests refused'){reviewed_build_identity!(freeze)}
end
Dir.mktmpdir('full-capture-plugin-offline-') do |directory|
  prefix = File.join(directory, 'synthetic-install')
  FileUtils.mkdir_p(File.join(prefix, 'lib'))
  FileUtils.mkdir_p(File.join(prefix, 'share/search'))
  FileUtils.mkdir_p(File.join(prefix, 'share/ament_index/resource_index/nav2_core__pluginlib__plugin'))
  library = File.join(prefix, 'lib/libstable_goal_checker.so')
  xml = File.join(prefix, 'share/search/stable_goal_checker_plugin.xml')
  resource = File.join(prefix, 'share/ament_index/resource_index/nav2_core__pluginlib__plugin/search')
  repository = File.join(directory, 'repository.xml')
  original_xml = '<library path="stable_goal_checker"><class type="search::StableGoalChecker" base_class_type="nav2_core::GoalChecker"/></library>'
  # Clearly synthetic bytes exercise identity checks; never loaded as a library.
  File.binwrite(library, "\x7fELF SYNTHETIC_OFFLINE_ONLY search::StableGoalChecker")
  File.write(xml, original_xml); File.write(repository, original_xml)
  File.write(resource, "share/search/stable_goal_checker_plugin.xml\n")
  freeze = {'goal_checker_runtime_reviewed_by_root'=>true,'goal_checker_library_sha256'=>checksum(library)}
  check.call('matching synthetic installed artifacts accepted') { reviewed_goal_checker!(freeze, prefix, repository).size==4 }
  reject.call('runtime root review absent refused') { reviewed_goal_checker!(freeze.merge('goal_checker_runtime_reviewed_by_root'=>false), prefix, repository) }
  reject.call('library placeholder hash refused') { reviewed_goal_checker!(freeze.merge('goal_checker_library_sha256'=>'REPLACE'), prefix, repository) }
  reject.call('changed library hash refused') { reviewed_goal_checker!(freeze.merge('goal_checker_library_sha256'=>'b'*64), prefix, repository) }
  File.write(repository, '<library path="other"/>')
  reject.call('repository installed XML drift refused') { reviewed_goal_checker!(freeze, prefix, repository) }
  File.write(repository, original_xml)
  File.write(resource, "share/other/plugins.xml\n")
  reject.call('wrong pluginlib resource refused') { reviewed_goal_checker!(freeze, prefix, repository) }
  File.write(resource, "share/search/stable_goal_checker_plugin.xml\nshare/other/plugins.xml\n")
  reject.call('ambiguous resource entries refused') { reviewed_goal_checker!(freeze, prefix, repository) }
  File.write(resource, "share/search/stable_goal_checker_plugin.xml\n")
  %w[path type base_class_type name].each do |field|
    bad = REXML::Document.new(original_xml)
    element = field=='path' ? bad.root : bad.root.elements['class']
    element.attributes[field] = 'wrong'
    text = bad.to_s; File.write(xml,text);File.write(repository,text)
    reject.call("wrong XML #{field} refused") { reviewed_goal_checker!(freeze, prefix, repository) }
  end
  File.write(xml,original_xml);File.write(repository,original_xml)
  File.binwrite(library, "\x7fELF SYNTHETIC_OFFLINE_ONLY no_expected_class")
  bad=freeze.merge('goal_checker_library_sha256'=>checksum(library))
  reject.call('missing compiled class string refused') { reviewed_goal_checker!(bad, prefix, repository) }
  File.unlink(resource)
  reject.call('missing installed resource refused') { reviewed_goal_checker!(freeze, prefix, repository) }
end
native_v2 = {'collector_protocol_version'=>2,'source_context_identity'=>identity,
  'collector_source_sha256'=>NATIVE_SOURCE_SHA,'collector_binary_sha256'=>NATIVE_BINARY_SHA}
check.call('matching native v2 provenance accepted') { native_v2_identity!(native_v2, identity) }
reject.call('missing native protocol refused') { native_v2_identity!(native_v2.reject { |k,_| k=='collector_protocol_version' }, identity) }
reject.call('legacy native protocol refused') { native_v2_identity!(native_v2.merge('collector_protocol_version'=>1), identity) }
reject.call('string native protocol refused') { native_v2_identity!(native_v2.merge('collector_protocol_version'=>'2'), identity) }
reject.call('wrong native source refused') { native_v2_identity!(native_v2.merge('collector_source_sha256'=>'b'*64), identity) }
reject.call('wrong native binary refused') { native_v2_identity!(native_v2.merge('collector_binary_sha256'=>'b'*64), identity) }
reject.call('wrong native context refused') { native_v2_identity!(native_v2.merge('source_context_identity'=>'b'*64), identity) }
puts JSON.generate({checks: passed, passed: passed, failed: 0, launch_section_evaluated: false,
  ROS_or_Gazebo_invoked: false, capture_driver_runtime_validated: false})
