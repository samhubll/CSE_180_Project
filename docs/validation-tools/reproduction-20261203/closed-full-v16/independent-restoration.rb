require 'json';require 'yaml'
run=ARGV.fetch(0);errors=[];values={};after=run+'/controller-after.yaml';events=run+'/mission.json.events.jsonl'
begin
 raise 'Actual controller-after.yaml missing' unless File.file?(after)
 event=File.readlines(events).map{|line|JSON.parse(line)}.find{|e|e['event']=='nav2_parameters_snapshotted'};raise 'Actual parameter-snapshot event missing' unless event
 p=YAML.safe_load(File.read(after)).values.first.fetch('ros__parameters')
 flatten=lambda{|h,pre=''|h.each_with_object({}){|(k,v),out|key=pre.empty? ? k : pre+'.'+k;v.is_a?(Hash) ? out.merge!(flatten.call(v,key)) : out[key]=v}};p=flatten.call(p)
 expected={'general_goal_checker.xy_goal_tolerance'=>event.fetch('xy_tolerance'),'general_goal_checker.yaw_goal_tolerance'=>event.fetch('yaw_tolerance'),'general_goal_checker.stateful'=>event.fetch('stateful'),'progress_checker.required_movement_radius'=>event.fetch('progress_radius_m'),'FollowPath.GoalAngleCritic.threshold_to_consider'=>event.fetch('goal_angle_activation_m'),'FollowPath.PathAngleCritic.threshold_to_consider'=>event.fetch('path_angle_deactivation_m'),'FollowPath.GoalAngleCritic.enabled'=>event.fetch('goal_angle_enabled')}
 values=expected.to_h{|k,v|[k,{expected:v,actual:p[k],matches:p[k]==v}]}
rescue StandardError=>e;errors<<e.message;end
puts JSON.pretty_generate({scope:'Independent actual7 readback vs originalruntime snapshot; missing/failure retained',all_seven_restored:errors.empty?&&values.size==7&&values.values.all?{|v|v[:matches]},errors:errors,values:values})
