p=YAML.safe_load(File.read(ARGV[0])).values.first.fetch('ros__parameters')
e={'use_sim_time'=>true,'mission_mode'=>'smoke','source_identity'=>ARGV[1],'smoke_waypoints'=>1,'smoke_start_index'=>52,'max_depth_m'=>10.0,'min_confidence'=>0.5}
raise 'Actual private depth10/source/route settings wrong' unless e.all?{|k,v|p[k]==v}
