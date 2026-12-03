# Exact seven-value readback and real post-terminal odometry; no ROS calls here.
module FullPostTerminal
  FIELDS = {
    'general_goal_checker.xy_goal_tolerance' => 'xy_tolerance',
    'general_goal_checker.yaw_goal_tolerance' => 'yaw_tolerance',
    'general_goal_checker.stateful' => 'stateful',
    'progress_checker.required_movement_radius' => 'progress_radius_m',
    'FollowPath.GoalAngleCritic.threshold_to_consider' => 'goal_angle_activation_m',
    'FollowPath.PathAngleCritic.threshold_to_consider' => 'path_angle_deactivation_m',
    'FollowPath.GoalAngleCritic.enabled' => 'goal_angle_enabled'
  }.freeze
  def self.restoration(mission, events, dump, identity, hashes)
    raise 'Actual current full mission/events required for restoration comparison' unless
      mission['source_identity'] == identity && mission['mode'] == 'full' &&
      %w[completed failed cancelled].include?(mission['status']) && events.is_a?(Array)
    original = events.find { |e| e['event'] == 'nav2_parameters_snapshotted' }
    raise 'Original runtime seven-parameter snapshot missing' unless original &&
      FIELDS.values.all? { |key| original.key?(key) }
    flat = lambda do |h, prefix = ''|
      h.each_with_object({}) do |(key,value), out|
        name = prefix.empty? ? key : prefix + '.' + key
        value.is_a?(Hash) ? out.merge!(flat.call(value,name)) : out[name] = value
      end
    end
    params = flat.call(dump.values.first.fetch('ros__parameters'))
    checks = FIELDS.to_h do |name,event_field|
      expected = original.fetch(event_field)
      raise 'Original runtime snapshot contains invalid scalar' unless
        [true,false].include?(expected) || (expected.is_a?(Numeric) && expected.finite? && expected >= 0)
      [name, {expected: expected, actual: params[name], matches: params.key?(name) && params[name] == expected}]
    end
    {scope: 'Actual post-terminal controller dump compared with first runtime original seven-value snapshot; independent of mission cleanup flag',
     source_identity: identity, terminal_status: mission['status'], cleanup_reported: mission['cleanup'],
     all_seven_restored: checks.values.all? { |row| row[:matches] }, checks: checks,
     mission_sha256: hashes.fetch(:mission), events_sha256: hashes.fetch(:events), dump_sha256: hashes.fetch(:dump),
     actual_dump_command_exit: hashes.fetch(:command_exit)}
  end
  def self.stopped!(metadata, mission, identity)
    IndependentFullDefault.stop!(metadata, identity)
    raise 'Actual ten-wall stopped collector incomplete or not after mission terminal' unless
      metadata['planned_collection_wall_sec'] == 10.0 && metadata['collection_wall_sec'].is_a?(Numeric) &&
      metadata['collection_wall_sec'] >= 10.0 && mission['end_sim_ns'].is_a?(Integer) &&
      mission['end_sim_ns'] > 0 && metadata['samples'].all? { |row| row['source_ns'] >= mission['end_sim_ns'] }
    true
  end
end
