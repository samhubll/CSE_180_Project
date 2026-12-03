# Pure completed-capture predicate; reads only closed child metadata/current hold.
require 'json';require 'digest'
module TerminalCapture
 def self.valid!(name,exit_code,hold,meta,run,variant,parent)
  raise 'Only terminal-aware native/camera may finish before hold retirement' unless %w[native camera].include?(name)
  raise 'Nonzero capture exit' unless exit_code==0
  raise 'Current hold terminal missing' unless hold.is_a?(Hash)&&%w[completed failed cancelled].include?(hold['status'])
  raise 'Current hold identity/cleanup invalid' unless hold['source_identity']==variant&&hold['production_parent_source_identity']==parent&&hold['validation_only']==true&&hold['acceptance_pass_claimed']==false&&hold['end_sim_ns'].is_a?(Integer)&&hold['start_sim_ns'].is_a?(Integer)&&hold['end_sim_ns']>hold['start_sim_ns']&&hold['stopped']==true&&hold.dig('cleanup','worker_reaped')==true&&hold.dig('cleanup','nav2_parameters_restored')==true
  raise 'Capture terminal/context mismatch' unless meta.is_a?(Hash)&&meta['source_context_identity']==variant&&meta['use_sim_time']==true&&meta['collection_completed']==true&&meta['interrupted']==false&&meta['fault'].to_s.empty?&&meta['mission_result_path']==File.expand_path(run+'/hold.json')
  if name=='native'
   raise 'Incomplete/native terminal not independently matched' unless meta['collector_protocol_version']==2&&meta['pass']==true&&meta['recording_checks_pass']==true&&meta['mission_status']==hold['status']&&meta['mission_interval_covered']==true&&meta['stop_reason']=='matching_mission_terminal_and_native_tail'&&meta['first_source_ns'].is_a?(Integer)&&meta['last_source_ns'].is_a?(Integer)&&meta['first_source_ns']<=hold['start_sim_ns']&&meta['last_source_ns']>=hold['end_sim_ns']
  else
   raise 'Incomplete/camera terminal not independently matched' unless meta['recorder_protocol_version']==5&&meta['recording_only_pass']==true&&meta['matching_mission_terminal_seen']==true&&meta['mission_terminal_status']==hold['status']&&meta['recording_status']=='complete_after_matching_terminal'&&meta['end_reason']=='matching_new_mission_terminal_and_wall_tail'&&meta['budget_exhausted']==false&&meta['dropped_by_reason']=={}&&meta.dig('profile','capture_empty_arrays')==true
  end
  true
 end
end
if $PROGRAM_NAME==__FILE__
 run,name,code=ARGV;raise 'Usage terminal-capture.rb RUN NAME EXIT_CODE' unless ARGV.size==3
 h=JSON.parse(File.read(run+'/hold.json'));path=run+(name=='native' ? '/native-poses.meta.json':'/camera/manifest.json');m=JSON.parse(File.read(path));variant=File.read(run+'/variant-source-identity.txt').strip;parent=File.read(run+'/source-identity.txt').strip
 TerminalCapture.valid!(name,Integer(code),h,m,run,variant,parent)
 puts JSON.generate({matching_terminal_capture:true,capture:name,actual_exit:Integer(code),hold_status:h['status'],hold_result_sha256:Digest::SHA256.file(run+'/hold.json').hexdigest,capture_metadata_sha256:Digest::SHA256.file(path).hexdigest,source_context_identity:variant,bounded_hold_retirement_required:true,stopped_odometry_and_all7restored_still_required:true,acceptance_PASS_claimed:false})
end
