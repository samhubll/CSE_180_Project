# Saved evidence binding only; no ROS/control and never sets root approval flags.
require 'json';require 'digest';require 'yaml';require 'fileutils'
base=File.expand_path(__dir__)
source=base+'/runner/capture.rb'
eval(File.read(source).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,source)
unless ARGV.size==5 && ARGV.all?{|p|p.start_with?('/')}
  abort 'bind-reviewed-files.rb NEW_FREEZE.json ACTUAL_WORLD_REVIEW_DIRECTORY ACTUAL_POSTBASIC_REVIEW_DIRECTORY ACTUAL_FRESH_RUNTIME_REVIEW.json ACTUAL_BASIC_PROTOCOL.json'
end
output,world_review,post,fresh_review,basic_protocol=ARGV
raise 'Never overwrite reviewed or draft evidence' if File.exist?(output)
f=read_json(base+'/freeze.depth10.DRAFT-NOT-READY.json');c=f.fetch('independent_default_context')
c['fresh_runtime_review']={'path'=>fresh_review,'sha256'=>checksum(fresh_review)}
c['actual_BASIC_protocol_review']={'path'=>basic_protocol,'sha256'=>checksum(basic_protocol)}
faults=IndependentFullDefault.batch!(c.fetch('actual_BASIC_batch_directory'),f.fetch('production_identity'),c['actual_BASIC_protocol_review'],c.fetch('current_fault_lineage'))
pin=lambda{|p|raise 'Missing actual saved receipt '+p unless File.file?(p);{'path'=>p,'sha256'=>checksum(p)}}
names=%w[source-identity.txt startup-complete.json startup-log-excerpt.txt actual-robot-description.urdf actual-robot-description-check.json]
raise 'Fresh source review is from another source' unless File.read(world_review+'/source-identity.txt').strip==f['production_identity']
f['localization_description_freeze']['current_world_review_directory']=world_review
f['localization_description_freeze']['review_file_sha256']=names.to_h{|name|[name,pin.call(world_review+'/'+name)['sha256']]}
files={'post_BASIC_current_controller_dump'=>'controller-after.yaml',
 'post_BASIC_seven_parameter_receipt'=>'parameter-restoration-check.json',
 'post_BASIC_stopped_receipt'=>'stopped-odom.json',
 'post_BASIC_environment_receipt'=>'environment-a4.json',
 'post_BASIC_default_scene_receipt'=>'default-scene-review.json'}
files.each{|key,name|c[key]=pin.call(post+'/'+name)}
f['review_note']='Actual saved fresh-world/post-BASIC files bound only. All FULL approval flags remain false until root actually reviews them. E7/coverage failed or pending; no full or overall PASS inferred.'
c['actual_BASIC_batch_current_status']='ORIGINAL_BATCH_EXIT1_BASIC4_STRICT_SUBSET_AND_NEW_CLOSED_F1F2_RETRY0_VERIFIED_BY_BINDER'
c['current_fault_lineage']['retry_actual_outcome']='ACTUAL_CLOSED_OWNER0_AND_BOTH_STRICT_CURRENT_F1_F2_VERIFIED_BY_BINDER'
c['current_fault_lineage']['retry_results_inspected']=true
c['current_fault_lineage']['retry_strict_prerequisite_verified_by_binder']=true
# All root review booleans deliberately retain their unapproved draft values.
raise 'Binder must not infer full approval' unless IndependentFullDefault::FLAGS.all?{|k|c[k]==false}
File.open(output,File::WRONLY|File::CREAT|File::EXCL,0600){|io|io.write(JSON.pretty_generate(f)+"\n");io.flush;io.fsync}
puts JSON.generate({path:output,sha256:checksum(output),root_flags_set:false,full_ready:false,E7_PASS_claimed:false})
