require 'json';require 'digest';require 'time'
run=ARGV.fetch(0);review=JSON.parse(File.read(run+'/root-review.json'))
%w[current_world_and_fixture_reviewed_by_root fixture_native_id_pose_and_nonpenetration_reviewed_by_root defaults_unchanged_reviewed_by_root].each{|key|raise "Root review missing: #{key}" unless review[key]==true}
require_relative 'readiness'
ready_for_stop53!(review)
parent=File.read(run+'/source-identity.txt').strip;variant=File.read(run+'/variant-source-identity.txt').strip
Dir.glob('/proc/[0-9]*/cmdline').each do |p|
 begin
  args=File.binread(p).split(0.chr)
  raise 'Another robot supervisor/worker is active' if args.any?{|a|a.end_with?('/lib/search/search','/build/e7_long_view','/navigator_worker')}
 rescue Errno::ENOENT,Errno::ESRCH;next;end
end
raise 'Wrong required lineage' unless parent=='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'&&variant=='d4bbdd25ca1e8bac5ec983eccc5ee32079d4828b4faa554fa9d6c8aed5b55e80'
sha=lambda{|p|Digest::SHA256.file(p).hexdigest}
manifest=JSON.parse(File.read('/tmp/cse180-e7-long-view-depth10-9df-prep-20261203/build-evidence-manifest.json'))
manifest.fetch('artifact_pins').each{|f|raise 'Variant frozen input differs: '+f['path'] unless File.file?(f['path'])&&sha.call(f['path'])==f['sha256']}
point_manifest=JSON.parse(File.read('/tmp/cse180-e7-placement-collision-20261202/manifest.json'));point_manifest.fetch('artifacts').each{|a|raise 'Point-proof source/input changed: '+a['path'] unless File.file?(a['path'])&&sha.call(a['path'])==a['sha256']}
proof='/tmp/cse180-e7-placement-collision-20261202/result/result.json'
raise 'Point eligibility proof changed' unless sha.call(proof)=='a62426e34c6d76a8f6be214ca0e7da15b69575c1cbb6a2d5c4f64c66a59e8f78'
female=JSON.parse(File.read(proof)).fetch('cases').find{|c|c['scenario']=='e7-north-female'}
raise 'Source female collision eligibility not proved' unless female&&female['no_penetration_against_frozen_geometry']==true&&female['nearest_box_projection_gap_m']>0.0288
fixture=review.fetch('actual_fixture_result');f=JSON.parse(File.read(fixture))
actual=f.fetch('snapshots').select{|x|File.basename(x['path']).match?(/\Aafter-\d+-pose\.json\z/)}.max_by{|x|x['path']};raise 'Actual post-spawn pose snapshot missing' unless actual&&sha.call(actual['path'])==actual['sha256']
Stop53Binding.fixture!(f,JSON.parse(File.read(actual['path'])).fetch('pose'),review)
world=review.fetch('world_root');raise 'Wrong continuing world launch lineage' unless File.read(world+'/source-identity.txt').strip=='a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a'
raise 'Fixture receipt predates current world' unless Time.parse(f.fetch('finished_at_utc')).to_i>=File.mtime(world+'/warehouse/session.ready').to_i
pid,start,sid=File.read(world+'/warehouse/session.ready').split;x=File.read('/proc/'+pid+'/stat').split(') ',2).last.split
raise 'Current world owned token dead/reused' unless x[19]==start&&x[3]==sid&&!%w[Z X].include?(x[0])
detector=review.fetch('detector_owner');raise 'Detector wrong parent context/ended' unless File.read(detector+'/source-context.txt').strip==parent&&!File.exist?(detector+'/detector.exit')
d=JSON.parse(File.read(detector+'/detector-process.json'));x=File.read('/proc/'+d.fetch('pid').to_s+'/stat').split(') ',2).last.split
raise 'Detector token dead/reused' unless x[19]==d.fetch('start_ticks')&&!%w[Z X].include?(x[0])
profile=JSON.parse(File.read('/tmp/cse180-full-capture-v9-20261202/compression-profile.json'));profile.fetch('artifacts').each{|a|raise 'Compression dependency changed' unless sha.call(a['path'])==a['sha256']}
checks={ '/tmp/cse180-native-capture-v2-20261202/build/native_pose_capture'=>'a37dea4a333244b44e562dacd84c75e184550b04aacd7e9f5d3e5d86cd8cd0b6','/tmp/cse180-camera-reliable-v5-20261202/build/source_image_capture'=>'c679825a86a5d623e78e4c013f640044c68ee964bb9a03da743e0252f8631f0d'}
checks.each{|p,h|raise 'Recorder binary changed' unless File.executable?(p)&&sha.call(p)==h}
raise 'Actual current fixed-scene review hash differs' unless sha.call(review.fetch('fixed_scene_review'))==review.fetch('fixed_scene_review_sha256')
scene=JSON.parse(File.read(review.fetch('fixed_scene_review')));raise 'Current fixed-source scene differs' unless scene['source_identity']==parent&&scene['world_root']==world&&scene['world_launch_parent_source_identity']=='a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a'&&scene['fixed_include_count']==25&&scene['normal_physics_and_fixed_scene_unchanged']==true
protocol={actual_render_visibility_review_pending:true,scope:'PRIVATE exact retained stop53 one-female long-view recording; not production/full/globalE7 acceptance',production_parent_source_identity:parent,variant_source_identity:variant,validation_only:true,acceptance_pass_claimed:false,E7_pass_claimed:false,fixture_result:{path:fixture,sha256:sha.call(fixture)},source_point_eligibility:{path:proof,sha256:sha.call(proof),minimum_fixed_geometry_projection_gap_m:female['nearest_box_projection_gap_m']},current_world_owner:{path:world,pid:pid.to_i,start_ticks:start,sid:sid},global_stop:53,smoke_start_index:52,retained_source_xy_gate_m:0.05,route_modified:false,existing_headings:8,minimum_images_per_heading:20,minimum_dwell_sim_sec:10,settle_sim_sec:0.5,view_wall_cap_sec:60,outer_motion_wall_cap_sec:1800,timeout_cleanup_grace_wall_sec:120,camera_empty_arrays:true,camera_warmup_sim_sec:7,raw_topics:14,compression:profile,truth_never_passed_to_navigation:true,person_scoring_and_ROI_join_pending:true,positive_fixture_localization_pass_claimed:false,minimum_actual_distinct_fixture_admissions:2,maximum_fixture_horizontal_error_m:0.5,allow_extra_confirmed_tracks:false,empty_scan_does_not_pass_positive_criterion:true}
File.write(run+'/protocol.json',JSON.pretty_generate(protocol)+"\n")
