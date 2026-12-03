p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
abort 'Spin candidate differs' unless p['use_sim_time']==true && p['min_rotational_vel']==0.1 && p['max_rotational_vel']==0.6 && p['rotational_acc_lim']==0.5
