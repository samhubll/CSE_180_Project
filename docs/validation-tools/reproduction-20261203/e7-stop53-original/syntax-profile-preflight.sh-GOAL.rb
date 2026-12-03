p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
g=p.fetch('general_goal_checker')
abort 'Original heading critic disabled before mission' unless p.fetch('FollowPath').fetch('GoalAngleCritic').fetch('enabled')==true
abort 'Stable goal plugin profile differs' unless p['use_sim_time']==true && g['plugin']=='search::StableGoalChecker' && g['settle_duration']==1.0 && g['trans_stopped_velocity']==0.01 && g['rot_stopped_velocity']==0.02
