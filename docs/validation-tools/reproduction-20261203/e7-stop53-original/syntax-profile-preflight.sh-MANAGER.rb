p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
abort 'Manager startup override missing' unless p['use_sim_time']==true && p['bond_timeout']==15.0
