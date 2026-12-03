# Pure prerequisites only. Does not inspect NN counts or claim E7 success.
require 'json'
module BasicContext
 KEYS=%w[general_goal_checker.xy_goal_tolerance general_goal_checker.yaw_goal_tolerance general_goal_checker.stateful progress_checker.required_movement_radius FollowPath.GoalAngleCritic.threshold_to_consider FollowPath.PathAngleCritic.threshold_to_consider FollowPath.GoalAngleCritic.enabled].freeze
 def self.terminal!(h,cid)
  raise 'Prior NW not a terminal current-parent diagnostic' unless h['production_parent_source_identity']==cid&&h['validation_only']==true&&h['source_identity'].is_a?(String)&&h['source_identity'].match?(/\A[0-9a-f]{64}\z/)&&%w[completed failed cancelled].include?(h['status'])&&h['end_sim_ns'].is_a?(Integer)&&h['end_sim_ns']>0
  # A failed/NN0 prior diagnostic may be CLOSED; its result remains failed.
  h['end_sim_ns']
 end
 def self.stop!(d,allowed,min_source)
  s=d.fetch('samples');raise 'Current stopped capture not complete/current' unless d['pass']==true&&d['collection_completed']==true&&d['interrupted']==false&&d['use_sim_time']==true&&allowed.include?(d['source_context_identity'])&&s.size>=2
  raise 'Current actual three-sim stopped span missing' unless s.last['source_ns']-s.first['source_ns']>=3_000_000_000&&s.all?{|x|x['valid']==true&&x['source_ns']>=min_source&&x['source_ns']<=d['last_clock_ns']&&Math.hypot(*x['linear_velocity_xyz'].take(2))<=0.02&&x['angular_velocity_xyz'][2].abs<=0.03}&&s.each_cons(2).all?{|a,z|z['source_ns']>a['source_ns']&&z['source_ns']-a['source_ns']<=250_000_000}
 end
 def self.restoration!(r,params)
  c=r.fetch('checks');raise 'All seven actual parameters not restored' unless r['all_seven_restored']==true&&c.keys.sort==KEYS.sort&&KEYS.all?{|k|x=c.fetch(k);x['matches']==true&&x['actual']==x['expected']&&params[k]==x['actual']}
 end
 def self.defaults!(r,cid)
  raise 'Restored defaults/absence of owned fixtures unverified' unless r['source_identity']==cid&&r['all_owned_validation_fixtures_absent']==true&&r['default_native_ids_and_poses_unchanged']==true&&r['normal_physics_and_fixed_scene_unchanged']==true
 end
end
