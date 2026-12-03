# Adapted from frozen E7v8 terminal predicate for normal DEFAULT/full context.
# Pure matching predicate; no process/ROS calls and no acceptance inference.
module FullTerminalCapture
  def self.valid!(name, code, mission, metadata, run, identity)
    raise 'Only native/camera may retire before mission owner' unless %w[native camera].include?(name)
    raise 'Nonzero critical collector exit' unless code == 0
    raise 'Current complete terminal mission context missing' unless mission.is_a?(Hash) &&
      mission['schema_version'] == 1 && mission['source_identity'] == identity && mission['mode'] == 'full' &&
      mission['waypoints_required'] == 74 && mission['views_required'] == 592 &&
      %w[completed failed cancelled].include?(mission['status']) &&
      mission['start_sim_ns'].is_a?(Integer) && mission['end_sim_ns'].is_a?(Integer) &&
      mission['end_sim_ns'] > mission['start_sim_ns'] && mission['stopped'] == true &&
      mission.dig('cleanup','worker_reaped') == true && mission.dig('cleanup','nav2_parameters_restored') == true
    raise 'Terminal collector does not independently match current full mission' unless metadata.is_a?(Hash) &&
      metadata['source_context_identity'] == identity && metadata['use_sim_time'] == true &&
      metadata['collection_completed'] == true && metadata['interrupted'] == false &&
      metadata['fault'].to_s.empty? && metadata['mission_result_path'] == File.expand_path(run + '/mission.json')
    if name == 'native'
      raise 'Native interval/current terminal incomplete' unless metadata['collector_protocol_version'] == 2 &&
        metadata['pass'] == true && metadata['recording_checks_pass'] == true &&
        metadata['mission_status'] == mission['status'] && metadata['mission_interval_covered'] == true &&
        metadata['stop_reason'] == 'matching_mission_terminal_and_native_tail' &&
        metadata['first_source_ns'].is_a?(Integer) && metadata['last_source_ns'].is_a?(Integer) &&
        metadata['first_source_ns'] <= mission['start_sim_ns'] && metadata['last_source_ns'] >= mission['end_sim_ns']
    else
      raise 'Camera interval/current terminal incomplete' unless metadata['recorder_protocol_version'] == 5 &&
        metadata['recording_only_pass'] == true && metadata['matching_mission_terminal_seen'] == true &&
        metadata['mission_terminal_status'] == mission['status'] &&
        metadata['recording_status'] == 'complete_after_matching_terminal' &&
        metadata['end_reason'] == 'matching_new_mission_terminal_and_wall_tail' &&
        metadata['budget_exhausted'] == false && metadata['dropped_by_reason'] == {} &&
        metadata.dig('profile','capture_empty_arrays') == false
    end
    true
  end
end
