# Pure saved-evidence/static-file fixtures only. Never executes capture main.
require 'tmpdir'
source = File.join(__dir__, 'capture.rb')
eval(File.read(source).split('# Do not run this template until', 2).first, TOPLEVEL_BINDING, source)
checks = []
check = lambda { |name, &block| raise "FAIL: #{name}" unless block.call; checks << name }
reject = lambda do |name, &block|
  refused = false
  begin; block.call; rescue StandardError; refused = true; end
  check.call(name) { refused }
end
identity = 'a' * 64 # Synthetic fixture context only; never a root freeze.
Dir.mktmpdir('v9-SYNTHETIC-STATIC-GUARD-ONLY-') do |directory|
  prefix = File.join(directory, 'install')
  repository = File.join(directory, 'repository')
  upstream = File.join(directory, 'upstream')
  proof = File.join(directory, 'reviewed-fixture')
  FileUtils.mkdir_p(proof)
  roots = {prefix => File.join(WORKSPACE, 'install/search'), repository => PROJECT}
  role_files = {
    'initializer_binary' => [prefix, 'lib/search/localization_initializer'],
    'initializer_source' => [repository, 'search/src/localization_initializer.cpp'],
    'initializer_policy' => [repository, 'search/include/search/localization_startup.hpp'],
    'generator_source' => [repository, 'scripts/newcalibrated-description.rb'],
    'source_calibration_spec' => [repository, 'search/description/calibration.json'],
    'installed_calibration_spec' => [prefix, 'share/search/description/calibration.json'],
    'installed_provenance' => [prefix, 'share/search/description/provenance.json'],
    'installed_stock_description' => [prefix, 'share/search/description/turtlebot4-stock.urdf'],
    'installed_calibrated_description' => [prefix, 'share/search/description/turtlebot4-calibrated.urdf'],
    'source_launch' => [repository, 'search/launch/warehouse.launch.xml'],
    'installed_launch' => [prefix, 'share/search/launch/warehouse.launch.xml'],
    'source_profile' => [repository, 'search/config/warehouse.yaml'],
    'installed_profile' => [prefix, 'share/search/config/warehouse.yaml']
  }
  paths = role_files.transform_values do |root, relative|
    destination = File.join(root, relative)
    FileUtils.mkdir_p(File.dirname(destination))
    FileUtils.cp(File.join(roots.fetch(root), relative), destination)
    destination
  end
  spec = read_json(paths.fetch('source_calibration_spec'))
  spec.fetch('upstream_xacro_sha256').each_key do |relative|
    destination = File.join(upstream, relative)
    FileUtils.mkdir_p(File.dirname(destination))
    FileUtils.cp(File.join('/opt/ros/jazzy/share/nav2_minimal_tb4_description', relative), destination)
  end
  startup = {'source_identity'=>identity,'startup_initialization_completed'=>true,'initializer_process_exit'=>0,
    'published_prior_count'=>1,'fresh_nonzero_covariance_amcl_response_observed'=>true,'use_sim_time'=>true,
    'configured_set_initial_pose'=>false,'truth_seed_or_runtime_reset'=>false,'SYNTHETIC_OFFLINE_TEST_ONLY'=>true}
  File.write(File.join(proof, 'source-identity.txt'), identity + "\n")
  File.write(File.join(proof, 'startup-complete.json'), JSON.generate(startup))
  File.write(File.join(proof, 'startup-log-excerpt.txt'),
    "SYNTHETIC_OFFLINE_ONLY STARTUP_PRIOR_PUBLISHED source_ns=123456 count=1\nSYNTHETIC_OFFLINE_ONLY STARTUP_INITIALIZATION_COMPLETE\n")
  FileUtils.cp(paths.fetch('installed_calibrated_description'), File.join(proof, 'actual-robot-description.urdf'))
  rsp = {'source_identity'=>identity,'actual_RSP_semantics_verified'=>true,'only_plugin_field_changed'=>true,
    'physical_geometry_unchanged'=>true,'effective_track_m'=>spec.fetch('effective_separation_m'),
    'actual_description_sha256'=>checksum(File.join(proof, 'actual-robot-description.urdf')),'SYNTHETIC_OFFLINE_TEST_ONLY'=>true}
  File.write(File.join(proof, 'actual-robot-description-check.json'), JSON.generate(rsp))
  names = %w[source-identity.txt startup-complete.json startup-log-excerpt.txt actual-robot-description.urdf actual-robot-description-check.json]
  review = {'initializer_source_ELF_pair_reviewed_by_root'=>true,'current_world_startup_complete_reviewed_by_root'=>true,
    'current_world_RSP_description_reviewed_by_root'=>true,'artifact_sha256'=>paths.transform_values { |p| checksum(p) },
    'current_world_review_directory'=>proof,'review_file_sha256'=>names.to_h { |n| [n, checksum(File.join(proof,n))] }}
  freeze = {'localization_description_freeze'=>review}
  call = lambda { reviewed_localization_description!(freeze, identity, prefix, repository, upstream) }
  baseline = call.call
  check.call('complete synthetic saved evidence and actual pinned resource bytes accepted') { baseline[:artifacts].size == 32 }
  check.call('initialpose count during full explicitly unnecessary') { baseline[:initialpose_message_count_during_full_required] == false }
  check.call('saved evidence is not claimed live-resampled') { baseline[:live_world_state_resampled_by_driver] == false }
  reject.call('placeholder CID rejected') { reviewed_localization_description!(freeze, 'REPLACE', prefix, repository, upstream) }
  %w[initializer_source_ELF_pair_reviewed_by_root current_world_startup_complete_reviewed_by_root current_world_RSP_description_reviewed_by_root].each do |flag|
    review[flag] = false
    reject.call("absent #{flag} refused") { call.call }
    review[flag] = true
  end
  review['initializer_source_ELF_pair_reviewed_by_root'] = 'true'
  reject.call('string review boolean refused') { call.call }
  review['initializer_source_ELF_pair_reviewed_by_root'] = true
  mutate = lambda do |path, role, content, name|
    before=File.binread(path);old_pin=role && review['artifact_sha256'][role]
    begin
      File.binwrite(path,content)
      review['artifact_sha256'][role]=checksum(path) if role
      reject.call(name) { call.call }
    ensure
      File.binwrite(path,before)
      review['artifact_sha256'][role]=old_pin if role
    end
  end
  mutate.call(paths['initializer_binary'],'initializer_binary','NOT_ELF','nonELF refused despite updated hash')
  mutate.call(paths['initializer_binary'],'initializer_binary',"\x7fELF no initializer markers",'missing compiled markers refused despite updated hash')
  mutate.call(paths['initializer_policy'],nil,'changed','source change refused')
  mutate.call(paths['installed_profile'],'installed_profile','changed','source installed profile mismatch refused')
  # Both source and installed copies can agree on a wrong policy: still refuse.
  before_profiles=%w[source_profile installed_profile].to_h { |r| [r,File.read(paths[r])] }
  before_pins=review['artifact_sha256'].dup
  wrong_profile=YAML.safe_load(before_profiles['source_profile'],aliases:true)
  wrong_profile['amcl']['ros__parameters']['set_initial_pose']=true
  %w[source_profile installed_profile].each { |r|File.write(paths[r],wrong_profile.to_yaml);review['artifact_sha256'][r]=checksum(paths[r]) }
  reject.call('matching but automatic zero-covariance startup profiles refused') { call.call }
  wrong_profile['amcl']['ros__parameters']['set_initial_pose']=false
  wrong_profile['amcl']['ros__parameters']['use_sim_time']=false
  %w[source_profile installed_profile].each { |r|File.write(paths[r],wrong_profile.to_yaml);review['artifact_sha256'][r]=checksum(paths[r]) }
  reject.call('matching but explicit wall-time profiles refused') { call.call }
  before_profiles.each { |r,text|File.write(paths[r],text) };review['artifact_sha256']=before_pins
  upstream_file=File.join(upstream,spec.fetch('upstream_xacro_sha256').keys.first)
  mutate.call(upstream_file,nil,'changed','upstream source drift refused')
  extra=File.join(upstream,'urdf/unreviewed.xacro');File.write(extra,'<robot/>')
  reject.call('extra upstream xacro refused') { call.call };File.unlink(extra)
  prov=read_json(paths['installed_provenance']);prov['single_field_semantic_diff_verified']=false
  mutate.call(paths['installed_provenance'],'installed_provenance',JSON.generate(prov),'false provenance assertion refused')
  proof_mutate=lambda do |name,value,label|
    path=File.join(proof,name);before=File.binread(path);old=review['review_file_sha256'][name]
    begin
      File.write(path,value);review['review_file_sha256'][name]=checksum(path)
      reject.call(label) { call.call }
    ensure
      File.binwrite(path,before);review['review_file_sha256'][name]=old
    end
  end
  proof_mutate.call('startup-complete.json',JSON.generate(startup.merge('published_prior_count'=>2)),'multiple startup publication refused')
  proof_mutate.call('startup-complete.json',JSON.generate(startup.merge('published_prior_count'=>1.0)),'floating startup count refused')
  proof_mutate.call('startup-complete.json',JSON.generate(startup.merge('startup_initialization_completed'=>false)),'incomplete startup refused')
  proof_mutate.call('startup-complete.json',JSON.generate(startup.merge('source_identity'=>'b'*64)),'wrong source startup refused')
  proof_mutate.call('startup-log-excerpt.txt','no actual markers','missing startup markers refused')
  proof_mutate.call('startup-log-excerpt.txt',File.read(File.join(proof,'startup-log-excerpt.txt'))*2,'ambiguous startup marker count refused')
  proof_mutate.call('actual-robot-description-check.json',JSON.generate(rsp.merge('actual_description_sha256'=>'b'*64)),'wrong RSP hash refused')
  proof_mutate.call('actual-robot-description-check.json',JSON.generate(rsp.merge('physical_geometry_unchanged'=>false)),'unreviewed RSP geometry refused')
  review['current_world_review_directory']='relative'
  reject.call('relative review prefix refused') { call.call };review['current_world_review_directory']=proof
  before=review['review_file_sha256']['startup-complete.json'];review['review_file_sha256']['startup-complete.json']='REPLACE'
  reject.call('placeholder proof hash refused') { call.call };review['review_file_sha256']['startup-complete.json']=before
  # Update all affected outer pins; semantic comparison must still reject geometry.
  actual=File.join(proof,'actual-robot-description.urdf');old_actual=File.read(actual);old_check=File.read(File.join(proof,'actual-robot-description-check.json'))
  xml=REXML::Document.new(old_actual);REXML::XPath.first(xml,"//joint[@name='left_wheel_joint']/origin").attributes['xyz']='0 .13 .04'
  File.write(actual,xml.to_s);changed_rsp=rsp.merge('actual_description_sha256'=>checksum(actual));File.write(File.join(proof,'actual-robot-description-check.json'),JSON.generate(changed_rsp))
  %w[actual-robot-description.urdf actual-robot-description-check.json].each { |n|review['review_file_sha256'][n]=checksum(File.join(proof,n)) }
  reject.call('RSP geometry change refused even when outer hashes updated') { call.call }
  File.write(actual,old_actual);File.write(File.join(proof,'actual-robot-description-check.json'),old_check)
end
example=read_json(File.join(__dir__,'freeze.example.json'))
check.call('production freeze example remains unapproved') { example['source_frozen']==false && example.fetch('localization_description_freeze').values_at('initializer_source_ELF_pair_reviewed_by_root','current_world_startup_complete_reviewed_by_root','current_world_RSP_description_reviewed_by_root').all?(false) }
check.call('all14 inherited topics retained with no initialpose') { TOPICS.size==14 && !TOPICS.include?('/initialpose') }
puts JSON.generate({checks:checks,passed:checks.size,failed:0,synthetic_guard_success_is_not_root_freeze:true,
  launch_section_evaluated:false,ROS_or_Gazebo_invoked:false,full_driver_runtime_validated:false})
