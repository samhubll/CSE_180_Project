# Saved evidence/static pins only; never initializes ROS or counts /initialpose.
def reviewed_localization_description!(freeze, identity,
  prefix = File.join(WORKSPACE, 'install/search'), repository = PROJECT,
  upstream = '/opt/ros/jazzy/share/nav2_minimal_tb4_description')
  raise 'Invalid reviewed source identity' unless identity.is_a?(String) && identity.match?(/\A[0-9a-f]{64}\z/)
  review = freeze.fetch('localization_description_freeze')
  %w[initializer_source_ELF_pair_reviewed_by_root current_world_startup_complete_reviewed_by_root
     current_world_RSP_description_reviewed_by_root].each do |key|
    raise "Missing actual root review: #{key}" unless review[key] == true
  end
  paths = {
    'initializer_binary' => File.join(prefix, 'lib/search/localization_initializer'),
    'initializer_source' => File.join(repository, 'search/src/localization_initializer.cpp'),
    'initializer_policy' => File.join(repository, 'search/include/search/localization_startup.hpp'),
    'generator_source' => File.join(repository, 'scripts/newcalibrated-description.rb'),
    'source_calibration_spec' => File.join(repository, 'search/description/calibration.json'),
    'installed_calibration_spec' => File.join(prefix, 'share/search/description/calibration.json'),
    'installed_provenance' => File.join(prefix, 'share/search/description/provenance.json'),
    'installed_stock_description' => File.join(prefix, 'share/search/description/turtlebot4-stock.urdf'),
    'installed_calibrated_description' => File.join(prefix, 'share/search/description/turtlebot4-calibrated.urdf'),
    'source_launch' => File.join(repository, 'search/launch/warehouse.launch.xml'),
    'installed_launch' => File.join(prefix, 'share/search/launch/warehouse.launch.xml'),
    'source_profile' => File.join(repository, 'search/config/warehouse.yaml'),
    'installed_profile' => File.join(prefix, 'share/search/config/warehouse.yaml')
  }
  pins = review.fetch('artifact_sha256')
  raise 'Missing/extra initializer/description pin roles' unless pins.keys.sort == paths.keys.sort
  verify = lambda do |path, expected|
    raise "Missing/changed reviewed artifact: #{path}" unless expected.is_a?(String) &&
      expected.match?(/\A[0-9a-f]{64}\z/) && File.file?(path) && checksum(path) == expected
  end
  paths.each { |role, path| verify.call(path, pins.fetch(role)) }
  binary = paths.fetch('initializer_binary')
  raise 'Initializer is not reviewed executable ELF' unless File.executable?(binary) &&
    File.binread(binary, 4) == "\x7fELF".b &&
    %w[STARTUP_PRIOR_PUBLISHED STARTUP_INITIALIZATION_COMPLETE].all? { |text| contains_bytes(binary, text) }
  %w[calibration_spec launch profile].each do |name|
    raise "Installed/source #{name} differs" unless checksum(paths.fetch("source_#{name}")) == checksum(paths.fetch("installed_#{name}"))
  end
  profile = YAML.safe_load(File.read(paths.fetch('source_profile')), aliases: true)
  amcl = profile.fetch('amcl').fetch('ros__parameters')
  raise 'Wrong startup AMCL/simulation policy' unless amcl['set_initial_pose'] == false && (!amcl.key?('use_sim_time') || amcl['use_sim_time'] == true)
  launch = REXML::Document.new(File.read(paths.fetch('source_launch')))
  candidate_arg = REXML::XPath.first(launch, '/launch/arg[@name="use_calibrated_description"]')
  sim_arg = REXML::XPath.first(launch, '/launch/arg[@name="use_sim_time"]')
  node = REXML::XPath.first(launch, '//node[@pkg="search"][@exec="localization_initializer"]')
  startup_param = node && node.get_elements('param').find { |item| item.attributes['name'] == 'startup_initialization' }
  sim_param = node && node.get_elements('param').find { |item| item.attributes['name'] == 'use_sim_time' }
  raise 'Missing reviewed initializer/candidate launch resource' unless candidate_arg &&
    candidate_arg.attributes['default'] == 'true' && sim_arg && sim_arg.attributes['default'] == 'true' &&
    sim_arg.get_elements('choice').map { |item| item.attributes['value'] }.sort == %w[True true] && node && startup_param && sim_param &&
    startup_param.attributes['value'] == 'true' && sim_param.attributes['value'] == '$(var use_sim_time)'
  spec = read_json(paths.fetch('installed_calibration_spec'))
  provenance = read_json(paths.fetch('installed_provenance'))
  source_pins = spec.fetch('upstream_xacro_sha256')
  actual_files = Dir.glob(File.join(upstream, 'urdf/**/*.xacro')).map { |p| p.delete_prefix(upstream + '/') }.sort
  raise 'Upstream xacro file set differs' unless source_pins.size == 13 && actual_files == source_pins.keys.sort
  source_pins.each { |relative, sha| verify.call(File.join(upstream, relative), sha) }
  raise 'Generated provenance disagrees with specification' unless
    provenance['upstream_xacro_sha256'] == source_pins && provenance['stock_semantic_sha256'] == spec['stock_semantic_sha256'] &&
    provenance['nominal_separation_m'] == spec['nominal_separation_m'] && provenance['effective_separation_m'] == spec['effective_separation_m'] &&
    provenance['single_field_semantic_diff_verified'] == true &&
    provenance['physical_joint_geometry_wheel_radius_and_sensors_unchanged'] == true
  output_roles = {'calibration.json' => paths.fetch('installed_calibration_spec'),
    'turtlebot4-stock.urdf' => paths.fetch('installed_stock_description'),
    'turtlebot4-calibrated.urdf' => paths.fetch('installed_calibrated_description')}
  generated = provenance.fetch('artifacts')
  raise 'Unexpected generated provenance artifact set' unless generated.is_a?(Array) && generated.size == 4
  output_roles.each do |name, installed|
    rows = generated.select { |row| File.basename(row.fetch('path')) == name }
    raise "Ambiguous/mismatched generated artifact: #{name}" unless rows.size == 1 && checksum(installed) == rows.first.fetch('sha256')
  end
  xacro = generated.select { |row| File.basename(row.fetch('path')) == 'xacro' }
  raise 'Missing/ambiguous xacro provenance' unless xacro.size == 1
  verify.call(xacro.first.fetch('path'), xacro.first.fetch('sha256'))
  load paths.fetch('generator_source') # Library entry only; $PROGRAM_NAME differs.
  stock = File.read(paths.fetch('installed_stock_description'))
  CalibratedDescription.verify(stock, File.read(paths.fetch('installed_calibrated_description')), spec)

  directory = review.fetch('current_world_review_directory')
  raise 'Require an actual absolute fixed world-review directory' unless directory.is_a?(String) && directory.start_with?('/') && File.directory?(directory)
  names = %w[source-identity.txt startup-complete.json startup-log-excerpt.txt actual-robot-description.urdf actual-robot-description-check.json]
  evidence_pins = review.fetch('review_file_sha256')
  raise 'Missing/extra current-world review files' unless evidence_pins.keys.sort == names.sort
  evidence = names.to_h { |name| [name, File.join(directory, name)] }
  evidence.each { |name, path| verify.call(path, evidence_pins.fetch(name)) }
  raise 'Startup/RSP review belongs to another source' unless File.read(evidence.fetch('source-identity.txt')).strip == identity
  startup = read_json(evidence.fetch('startup-complete.json'))
  raise 'Startup snapshot not complete/one-shot/simulated or wrong source' unless startup['source_identity'] == identity &&
    startup['startup_initialization_completed'] == true && startup['initializer_process_exit'].is_a?(Integer) && startup['initializer_process_exit'] == 0 &&
    startup['published_prior_count'].is_a?(Integer) && startup['published_prior_count'] == 1 && startup['fresh_nonzero_covariance_amcl_response_observed'] == true &&
    startup['use_sim_time'] == true && startup['configured_set_initial_pose'] == false &&
    startup['truth_seed_or_runtime_reset'] == false
  excerpt = File.read(evidence.fetch('startup-log-excerpt.txt'))
  prior_lines = excerpt.lines.select { |line| line.include?('STARTUP_PRIOR_PUBLISHED') }
  raise 'Missing/ambiguous actual startup marker excerpt' unless prior_lines.size == 1 &&
    excerpt.scan('STARTUP_INITIALIZATION_COMPLETE').size == 1 &&
    prior_lines.first.match?(/source_ns=[1-9][0-9]*\b/) && prior_lines.first.match?(/\bcount=1\b/)
  rsp = read_json(evidence.fetch('actual-robot-description-check.json'))
  actual = evidence.fetch('actual-robot-description.urdf')
  raise 'Wrong actual RSP snapshot or unchecked geometry' unless rsp['source_identity'] == identity &&
    rsp['actual_RSP_semantics_verified'] == true && rsp['only_plugin_field_changed'] == true &&
    rsp['physical_geometry_unchanged'] == true && rsp['effective_track_m'] == spec['effective_separation_m'] &&
    rsp['actual_description_sha256'] == checksum(actual)
  CalibratedDescription.verify(stock, File.read(actual), spec)
  all = paths.values + evidence.values + source_pins.keys.map { |p| File.join(upstream, p) } + [xacro.first.fetch('path')]
  {artifacts: all.uniq.map { |path| artifact(path) }, effective_track_m: spec['effective_separation_m'],
   reviewed_world_directory: directory, upstream_xacro_sha256: source_pins,
   saved_startup_and_RSP_evidence_verified: true, initialpose_message_count_during_full_required: false,
   live_world_state_resampled_by_driver: false}
end
