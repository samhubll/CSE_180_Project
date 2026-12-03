require 'json';require 'digest'
require '/tmp/cse180-e5-e6-depth10-9df-prep-20261203/qualification-binding'
require_relative 'bindings'
def ready_for_stop53!(review)
 %w[current_world_and_fixture_reviewed_by_root fixture_native_id_pose_and_nonpenetration_reviewed_by_root defaults_unchanged_reviewed_by_root root_reviewed_after_two_current9df_qualifications earlier_owned_E7_and_fault_fixtures_removed defaults_native_IDs_and_poses_unchanged current_BASIC_and_other_motion_owners_closed current_E5_recovery_and_other_motion_owners_closed obstacle_and_prior_fixtures_removed].each{|k|raise 'Root review false/missing: '+k unless review[k]==true}
 Stop53Binding.contract!(review)
 load '/tmp/cse180-e5-e6-depth10-9df-prep-20261203/check-build.rb';current_two_qualifiers!
 path=review['actual_fixture_result'];raise 'Need actual new closed fixture receipt' unless path.is_a?(String)&&path.start_with?('/')&&File.file?(path)&&Digest::SHA256.file(path).hexdigest==review['actual_fixture_result_sha256']
 f=JSON.parse(File.read(path));a=f.fetch('snapshots').select{|x|File.basename(x['path']).match?(/\Aafter-\d+-pose\.json\z/)}.max_by{|x|x['path']};raise 'Need exact actual post-spawn readback' unless a&&Digest::SHA256.file(a['path']).hexdigest==a['sha256'];Stop53Binding.fixture!(f,JSON.parse(File.read(a['path'])).fetch('pose'),review)
 body=review['root_actual_body_review'];raise 'Need actual new body/native review pin' unless body.is_a?(Hash)&&body['path'].is_a?(String)&&File.file?(body['path'])&&Digest::SHA256.file(body['path']).hexdigest==body['sha256']
 raise 'Current source-bound post-placement scene review missing' unless review['fixed_scene_review'].is_a?(String)&&File.file?(review['fixed_scene_review'])
 true
end
ready_for_stop53!(JSON.parse(File.read(ARGV.fetch(0)))) if $PROGRAM_NAME==__FILE__
