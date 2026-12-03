# Adapted existing strict BASIC sequential guard, now library-only/current9df case API.
require 'json';require 'yaml';require 'digest'
module CurrentBasicCase
 def self.verify!(root,profile,cid)
  raise 'Current BASIC case source is not9df' unless cid=='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
  manifest=JSON.parse(File.read(root+'/manifest.json'))
  expected_internal=profile=='F6-covariance' ? 'F6' : profile
  raise 'Wrong current predeclared BASIC manifest' unless manifest['source_identity']==cid&&manifest['profile']==expected_internal&&manifest['acceptance_records_written']==false
  raise 'Current BASIC runner exit not zero' unless File.read(root+'-runner.exit').strip=='0'
artifacts=[];read=lambda{|p|artifacts<<p;JSON.parse(File.read(p))};checks={}
m=read.call(root+'/mission.json');r=read.call(root+'/recovery/mission.json');a=read.call(root+'/assessment.json');capture=read.call(root+'/capture-review.json')
expected=profile.start_with?('F7-') ? 'cancelled' : 'failed'
raise 'wrong/incomplete actual fault result' unless m['source_identity']==cid&&m['status']==expected&&m['stopped']==true&&m['cleanup'].values.all?{|v|v==true}
raise 'false fault view completion' unless m['views_completed'].is_a?(Integer)&&m['views_completed']<m['views_required']
raise 'strict candidate assessment failed' unless File.read(root+'/assessment.exit').strip=='0'&&a.fetch('checks').values.all?{|v|v==true}&&a['acceptance_PASS_claimed']==false
raise 'independent capture review failed' unless capture['all_capture_and_recovery_checks']==true
raise 'ordinary recovery not completed/home/stopped' unless r['source_identity']==cid&&r['status']=='completed'&&r['views_completed']==8&&r['views_required']==8&&r['missed_views']==[]&&r['stopped']==true&&r['home_epoch_valid']==true&&r['home_navigation_action_succeeded']==true&&r['cleanup'].values.all?{|v|v==true}&&File.read(root+'/recovery/mission.exit').strip=='0'
raise 'return tolerance failed' unless r.dig('return','xy_error').between?(0,r['home_xy_tolerance_m'])&&r.dig('return','yaw_error').between?(0,r['home_yaw_tolerance_rad'])
checks['actual_fault_incomplete_and_strict_observer_assessment']=true;checks['actual_eight_view_recorded_home_recovery']=true
keys={'general_goal_checker.xy_goal_tolerance'=>'xy_tolerance','general_goal_checker.yaw_goal_tolerance'=>'yaw_tolerance','general_goal_checker.stateful'=>'stateful','progress_checker.required_movement_radius'=>'progress_radius_m','FollowPath.GoalAngleCritic.threshold_to_consider'=>'goal_angle_activation_m','FollowPath.PathAngleCritic.threshold_to_consider'=>'path_angle_deactivation_m','FollowPath.GoalAngleCritic.enabled'=>'goal_angle_enabled'}
pids=[];scopes=[]
['','/recovery'].each do|s|
 d=root+s;amcl=read.call(d+'/amcl-lfp-profile-check.json');raise 'Actual8a AMCL model/alpha receipt missing/stale' unless amcl['source_identity']==cid&&amcl['actual_profile_matches']==true&&amcl.dig('expected_and_actual','laser_model_type')=='likelihood_field_prob'&&amcl.dig('expected_and_actual','alpha4')==0.2&&amcl['yaml_sha256']==Digest::SHA256.file(d+'/amcl-lfp-before.yaml').hexdigest;mission=read.call(d+'/mission.json');bt=read.call(d+'/bt-profile-check.json');raise 'actual BT200 profile receipt missing/stale' unless bt['source_identity']==cid&&bt['actual_profile_matches']==true&&bt.dig('expected_and_actual','default_server_timeout')==200&&bt['yaml_sha256']==Digest::SHA256.file(d+'/bt-before.yaml').hexdigest;e=File.readlines(d+'/mission.json.events.jsonl').map{|l|JSON.parse(l)}.find{|v|v['event']=='nav2_parameters_snapshotted'};raise 'missing original parameter snapshot' unless e
 params=YAML.safe_load(File.read(d+'/controller-after.yaml')).values.first.fetch('ros__parameters');saved=read.call(d+'/parameter-restoration-check.json')
 raise 'restoration receipt mismatched' unless saved['all_seven_restored']==true&&saved['source_identity']==cid&&Digest::SHA256.file(d+'/mission.json').hexdigest==saved['mission_sha256']&&Digest::SHA256.file(d+'/controller-after.yaml').hexdigest==saved['dump_sha256']
 keys.each{|k,v|actual=k.split('.').reduce(params){|h,x|h.fetch(x)};raise 'actual Nav2 parameter not restored: '+k unless actual==e[v]&&saved.dig('checks',k,'actual')==actual&&saved.dig('checks',k,'matches')==true}
 %w[recorder native-poses camera].each{|n|raise 'capture exit nonzero: '+d+'/'+n unless File.read(d+'/'+n+'.exit').strip=='0'}
 %w[recorder native camera mission].each do|n|
  pid=Integer(File.read(d+'/'+n+'.pid'));raise "owned unit process still present #{pid}; root intervention required" if File.exist?('/proc/'+pid.to_s)
  token=n=='mission' ? d+'/mission-process.json' : root+'/owned-capture-'+pid.to_s+'.json'
  t=read.call(token);raise 'capture/mission PID receipt differs' unless t['pid'].to_i==pid&&t['start_ticks'].to_s.match?(/\A[0-9]+\z/);pids<<{pid:pid,start_ticks:t['start_ticks'],receipt:token,absent:true}
 end
 nm=read.call(d+'/native-poses.meta.json');cm=read.call(d+'/camera/manifest.json')
 raise 'native scope missing or partial' unless nm['source_context_identity']==cid&&nm['collector_protocol_version']==2&&nm['pass']==true&&nm['recording_checks_pass']==true&&nm['mission_interval_covered']==true&&nm['collection_completed']==true&&nm['interrupted']==false
 raise 'source-image scope missing or partial' unless cm['source_context_identity']==cid&&cm['recorder_protocol_version']==5&&cm['recording_only_pass']==true&&cm['collection_completed']==true&&cm['interrupted']==false&&cm['budget_exhausted']==false
 q=cm.fetch('RGB_subscription_qos').fetch('actual')
 raise 'actual CameraV5 reliable transport/source differs' unless q['reliability']=='reliable'&&q['durability']=='volatile'&&q['history']=='keep_last'&&q['depth']==50&&cm['collector_source_sha256']=='2dd50ca11623a0669b6a11deae69bfe6d6b3186d2b858e4ed142f6195eb7998f'&&cm['dropped_by_reason']=={}
 raise 'native status does not cover actual fault/recovery terminal' unless nm['mission_status']==mission['status']&&cm['mission_terminal_status']==mission['status']
 meta=YAML.safe_load(File.read(d+'/raw-bag/metadata.yaml')).fetch('rosbag2_bagfile_information');topics=meta.fetch('topics_with_message_count').to_h{|x|[x.fetch('topic_metadata').fetch('name'),x.fetch('message_count')]}
 required=%w[/clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel /search/mission_status /people/detections /people/markers /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info]
 raise 'raw topic missing/no messages' unless required.all?{|k|topics.fetch(k,0)>0}
 raise 'raw finalized files missing' unless meta.fetch('relative_file_paths').all?{|p|File.file?(d+'/raw-bag/'+p)&&File.size(d+'/raw-bag/'+p)>0}
 scopes<<{path:d,terminal:mission['status'],seven_actual_parameters_restored:true,raw_topic_counts:topics,camera_images:cm['captured_images'],native_status:nm['mission_status'],native_protocol:2,camera_protocol:5}
end
checks['both_actual_seven_parameter_restorations']=true;checks['both_full_recording_scopes_closed_and_metadata_valid']=true;checks['eight_owned_process_PID_receipts_absent']=true
out={scope:'Post-unit sequential-launch guard only; independent detailed evidence/acceptance remains separate',source_identity:cid,profile:profile,checks:checks,pass:true,acceptance_PASS_claimed:false,pids:pids,scopes:scopes}

  raise 'Current effective depth10 was not logged in fault and recovery' unless ['', '/recovery'].all?{|suffix|File.read(root+suffix+'/mission.log').include?('usable depth=0.3..10.0m')}
  artifacts += [root+'/manifest.json',root+'-runner.exit']
  ['', '/recovery'].each do |suffix|
   d=root+suffix
   artifacts += %w[mission.json.events.jsonl controller-after.yaml amcl-lfp-before.yaml bt-before.yaml raw-bag/metadata.yaml].map{|name|d+'/'+name}
   artifacts += %w[mission recorder native camera].flat_map{|name|[d+'/'+name+'.pid']}
  end
  # The original strict token checks above establish retirement; additionally
  # refuse selected source files with a writable FD before any later full start.
  selected=Dir.glob(root+'/**/*').select{|p|File.file?(p)}.to_h{|p|s=File.stat(p);[[s.dev,s.ino],p]}
  Dir.glob('/proc/[0-9]*/fd/*').each do |fd|
   begin;s=File.stat(fd);next unless selected.key?([s.dev,s.ino]);flags=File.read(fd.sub('/fd/','/fdinfo/')).lines.find{|l|l.start_with?('flags:')}.split.last.to_i(8);raise 'Current BASIC evidence writable' unless flags&3==0
   rescue Errno::ENOENT,Errno::ESRCH,Errno::EACCES;end
  end
  {proof:out,artifacts:artifacts.uniq.sort}
 end
end
