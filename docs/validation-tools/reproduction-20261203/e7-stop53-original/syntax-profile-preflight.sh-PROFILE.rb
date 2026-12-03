p=YAML.safe_load(File.read(ARGV[0])).fetch('/amcl').fetch('ros__parameters')
expected={'alpha4'=>0.2,'alpha1'=>0.2,'alpha2'=>0.2,'alpha3'=>0.02,'alpha5'=>0.2,'laser_max_range'=>20.0,'max_beams'=>180,'laser_model_type'=>'likelihood_field_prob','z_hit'=>0.5,'z_rand'=>0.5,'use_sim_time'=>true,'set_initial_pose'=>false}
abort "Actual AMCL candidate differs: #{expected.reject{|k,v|p[k]==v}}" unless expected.all?{|k,v|p[k]==v}
