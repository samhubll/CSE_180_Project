require_relative 'current-basic-case'
require_relative 'fresh-runtime'
require_relative 'fault-lineage'
# Independent DEFAULT evidence collection prerequisites only. No ROS/control/SQL.
module IndependentFullDefault
  WORLD = '/tmp/cse180-validation/20261203-depth10-fresh-world-01'.freeze
  PLAN = 'full-default74-depth10-evidence-v16'.freeze
  FLAGS = %w[root_approved_full_default_collection
    actual_prior_NW_closed_and_failed_cleanup_retained_reviewed
    fresh_world_epoch_and_startup_reviewed actual_default_scene_and_fixture_absence_reviewed
    actual_post_BASIC4_cleanup_and_current_health_reviewed no_other_motion_owner].freeze
  PARAMS = {
    'general_goal_checker.xy_goal_tolerance' => 0.25,
    'general_goal_checker.yaw_goal_tolerance' => 0.25,
    'general_goal_checker.stateful' => true,
    'progress_checker.required_movement_radius' => 0.5,
    'FollowPath.GoalAngleCritic.threshold_to_consider' => 0.5,
    'FollowPath.PathAngleCritic.threshold_to_consider' => 0.5,
    'FollowPath.GoalAngleCritic.enabled' => true
  }.freeze

  def self.pin!(row)
    raise 'Missing actual independent full-default evidence pin' unless row.is_a?(Hash) &&
      row['path'].is_a?(String) && row['path'].start_with?('/') && File.file?(row['path']) &&
      row['sha256'].is_a?(String) && row['sha256'].match?(/\A[0-9a-f]{64}\z/) &&
      Digest::SHA256.file(row['path']).hexdigest == row['sha256']
    row['path']
  end

  def self.environment!(e, identity)
    # Empty-person stationary samples can correctly fail B3/overall pass. This
    # requires only the declared actual A4 health, preserving those failures.
    raise 'Current independent environment/A4 snapshot failed or stale' unless
      e['source_identity'] == identity && e['use_sim_time'] == true &&
      e['collection_completed'] == true && e['interrupted'] == false &&
      e['a4_contract_pass'] == true && e['a4_metrics'].is_a?(Hash) &&
      %w[amcl_verified camera_contract clock_progression map_verified simulated_time tf_chain].all? { |k| e['a4_metrics'][k] == true } &&
      e['thresholds_consistent'] == true && e['clock_rewinds'] == 0 &&
      e['clock_progressions'].is_a?(Integer) && e['clock_progressions'] > 0 &&
      e['first_clock_ns'].is_a?(Integer) && e['last_clock_ns'].is_a?(Integer) &&
      e['last_clock_ns'] > e['first_clock_ns'] &&
      e['tf_chain'].is_a?(Hash) && !e['tf_chain'].empty? &&
      e['tf_chain'].values.all? { |v| v['available'] == true && v['finite'] == true }
    true
  end

  def self.stop!(d, identity)
    samples = d.fetch('samples')
    raise 'Current fresh-epoch stopped receipt failed' unless d['source_context_identity'] == identity &&
      d['pass'] == true && d['use_sim_time'] == true && d['collection_completed'] == true &&
      d['interrupted'] == false && samples.is_a?(Array) && samples.size >= 2 &&
      samples.last['source_ns'] - samples.first['source_ns'] >= 3_000_000_000 &&
      samples.all? { |s| s['valid'] == true && s['source_ns'].is_a?(Integer) && s['source_ns'] > 0 &&
        s['source_ns'] <= d['last_clock_ns'] && Math.hypot(*s['linear_velocity_xyz'].take(2)) <= 0.02 &&
        s['angular_velocity_xyz'][2].abs <= 0.03 } &&
      samples.each_cons(2).all? { |a,b| b['source_ns'] > a['source_ns'] && b['source_ns'] - a['source_ns'] <= 250_000_000 }
    # The old NW terminal belonged to another clock epoch. It is deliberately
    # absent from this source-time comparison, and its failed cleanup persists.
    true
  end

  def self.parameters!(receipt, dump, identity)
    flat = lambda do |h, prefix = ''|
      h.each_with_object({}) do |(key,value), out|
        name = prefix.empty? ? key : prefix + '.' + key
        value.is_a?(Hash) ? out.merge!(flat.call(value,name)) : out[name] = value
      end
    end
    params = flat.call(dump.values.first.fetch('ros__parameters'))
    checks = receipt.fetch('checks')
    raise 'Current post-BASIC seven source defaults not actually read back' unless
      receipt['source_identity'] == identity && receipt['all_seven_restored'] == true &&
      checks.keys.sort == PARAMS.keys.sort && PARAMS.all? do |name,value|
        row = checks.fetch(name)
        row['matches'] == true && row['actual'] == value && row['expected'] == value && params[name] == value
      end
    true
  end

  def self.batch!(directory,identity,protocol_pin,lineage=nil)
    raise 'Wrong NEW current BASIC4 batch root' unless directory=='/tmp/cse180-validation/20261203-depth10-current-basic-batch-01'
    protocol_path=pin!(protocol_pin);protocol=JSON.parse(File.read(protocol_path))
    index=protocol['smoke_start_index']
    raise 'Current BASIC4 declaration/source/indices missing' unless protocol['source_identity']==identity&&index.is_a?(Integer)&&index>=0&&
      protocol['known_positions_passed_to_production']==false&&protocol['movement_only_Gazebo']==true&&protocol['all_project_nodes_use_sim_time']==true
    # The entire six-case batch must retire before collecting full evidence,
    # even though only the first four are this specific safety prerequisite.
    raise 'Actual original audit and new F1/F2 retry binding remain pending' unless lineage.is_a?(Hash)
    original_owner_paths=CurrentFaultLineage.owner!(directory+'-driver-owner',1)
    original=CurrentFaultLineage.original_audit!(lineage,identity,directory)
    paths=[protocol_path]+original_owner_paths+original[:artifacts];proofs=[]
    specs={'F7-service'=>'depth10-basic4-01-F7-service','F7-sigint'=>'depth10-basic4-01-F7-sigint','F5'=>'depth10-basic4-01-F5','F6-covariance'=>'depth10-basic4-01-F6-covariance'}
    specs.each do |profile,name|
      root=directory+'/'+name
      manifest=JSON.parse(File.read(root+'/manifest.json'))
      raise 'Actual BASIC index differs from actual predeclared protocol' unless manifest['smoke_start_index']==index&&File.mtime(protocol_path)<=File.mtime(root+'/manifest.json')
      verified=CurrentBasicCase.verify!(root,profile,identity);paths+=verified[:artifacts];proofs<<verified[:proof]
    end
    paths+=%w[final.exit live-survivor-count session.ready].map{|name|directory+'-driver-owner/'+name}
    retry_proof=CurrentFaultLineage.retry!(lineage,identity)
    paths+=retry_proof[:artifacts]
    {artifacts:paths.uniq.sort,proofs:proofs+retry_proof[:proofs],closed_wall:[File.mtime(directory+'-driver-owner/final.exit'),retry_proof[:closed_wall]].max,original_batch_lineage:original[:proof],current_retry_lineage:retry_proof[:proof]}
  end

end

def reviewed_independent_default_context!(freeze, identity, detector_owner)
  c = freeze.fetch('independent_default_context')
  raise 'Independent DEFAULT root/current-context review remains pending' unless
    IndependentFullDefault::FLAGS.all? { |k| c[k] == true }
  raise 'Wrong independent DEFAULT-only collection plan' unless freeze['capture_plan_id'] == IndependentFullDefault::PLAN &&
    freeze['scenario_id'] == 'default-world' && freeze['collection_independent_of_E7_success'] == true &&
    freeze['E7_acceptance_status'] == 'FAILED_OR_PENDING_RETAINED_NO_PASS' &&
    c['world_root'] == IndependentFullDefault::WORLD && detector_owner == c['detector_owner'] &&
    detector_owner == IndependentFullDefault::WORLD + '/detector-owner'
  paths = []
  context_path=IndependentFullDefault.pin!(c.fetch('fresh_runtime_review'));paths<<context_path
  fresh_review=read_json(context_path)
  paths+=FreshRuntime.verify!(fresh_review,identity,IndependentFullDefault::WORLD,c)
  collect_pins=lambda do |value|
    if value.is_a?(Hash)
      paths<<IndependentFullDefault.pin!(value) if value['path'].is_a?(String)&&value['path'].start_with?('/')&&value['sha256'].is_a?(String)
      value.each_value{|child|collect_pins.call(child)}
    elsif value.is_a?(Array);value.each{|child|collect_pins.call(child)};end
  end
  collect_pins.call(fresh_review)
  %w[fresh_defaults_review fresh_seven_initialization fresh_stationary_health_review].each{|key|collect_pins.call(read_json(IndependentFullDefault.pin!(fresh_review.fetch(key))))}
  world_owner = IndependentFullDefault::WORLD + '/warehouse'
  raise 'Fresh world already has a terminal owner receipt' if File.exist?(world_owner + '/final.exit')
  world_pid, world_start, world_sid = File.read(world_owner + '/session.ready').split
  actual_world_token = process_token(Integer(world_pid))
  raise 'Fresh owned world dead/reused/stopped' unless actual_world_token &&
    actual_world_token[:start] == world_start && actual_world_token[:sid] == Integer(world_sid) &&
    actual_world_token[:uid] == Process.euid && !%w[Z X T].include?(actual_world_token[:state])
  paths << world_owner + '/session.ready'
  Dir.glob('/proc/[0-9]*/cmdline').each do |p|
    begin
      command = File.binread(p).split(0.chr)
      next if command.empty?
      raise 'Another Search/worker/E7 motion owner remains' if
        command.first.end_with?('/lib/search/search','/navigator_worker','/e7_long_view')
    rescue Errno::ENOENT, Errno::EACCES
      # Concurrent unrelated process exit is normal.
    end
  end
  basic=IndependentFullDefault.batch!(c.fetch('actual_BASIC_batch_directory'),identity,c.fetch('actual_BASIC_protocol_review'),c.fetch('current_fault_lineage'))
  paths+=basic[:artifacts]
  batch_terminal_wall=basic[:closed_wall]
  current = %w[post_BASIC_current_controller_dump post_BASIC_seven_parameter_receipt
    post_BASIC_stopped_receipt post_BASIC_environment_receipt post_BASIC_default_scene_receipt].to_h do |key|
    path = IndependentFullDefault.pin!(c.fetch(key)); paths << path
    raise 'Current full-default snapshot predates closed BASIC4 batch' unless File.mtime(path) >= batch_terminal_wall
    [key,path]
  end
  parameters = read_json(current['post_BASIC_seven_parameter_receipt'])
  raise 'Current seven-parameter receipt/dump hash differs' unless parameters['dump_sha256'] == checksum(current['post_BASIC_current_controller_dump'])
  IndependentFullDefault.parameters!(parameters,YAML.safe_load(File.read(current['post_BASIC_current_controller_dump'])),identity)
  IndependentFullDefault.stop!(read_json(current['post_BASIC_stopped_receipt']),identity)
  IndependentFullDefault.environment!(read_json(current['post_BASIC_environment_receipt']),identity)
  defaults = read_json(current['post_BASIC_default_scene_receipt'])
  raise 'Actual current default world/fixture absence unverified' unless defaults['source_identity'] == identity &&
    defaults['world_root'] == IndependentFullDefault::WORLD && defaults['all_owned_validation_fixtures_absent'] == true &&
    defaults['default_native_ids_and_poses_unchanged'] == true && defaults['normal_physics_and_fixed_scene_unchanged'] == true &&
    defaults['evidence'].is_a?(Array) && !defaults['evidence'].empty?
  paths += defaults['evidence'].map { |row| IndependentFullDefault.pin!(row) }
  {scope: 'Independent DEFAULT74 evidence prerequisites only; E7/coverage failure remains; no full/person acceptance inferred',
   capture_plan_id: IndependentFullDefault::PLAN, world_root: IndependentFullDefault::WORLD,
   old_NW_failed_cleanup_retained_not_repaired_by_fresh_initialization: true,
   old_short_qualifications_are_source_bound_historical_only: true,
   fresh_clock_is_separate_from_old_NW_terminal: true,
   BASIC4_subset_from_original_exit1_strict_guards_passed: true, original_batch_lineage: basic[:original_batch_lineage], current_F1_F2_retry_lineage: basic[:current_retry_lineage], fresh_current_health_stop_defaults_verified: true,
   E7_required_to_collect: false, E7_PASS_claimed: false, final_acceptance_PASS_claimed: false,
   artifacts: paths.uniq.sort.map { |path| artifact(path) }}
end
