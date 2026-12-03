# Current-CID closed qualification binding; no live or raw SQL readers.
def qualification_manifest_pin?(value,path,sha)
  if value.is_a?(Hash)
    return true if value['path']==path&&value['sha256']==sha
    return true if value[path]==sha
    return value.values.any?{|v|qualification_manifest_pin?(v,path,sha)}
  elsif value.is_a?(Array)
    return value.any?{|v|qualification_manifest_pin?(v,path,sha)}
  end
  false
end
def reviewed_qualification_binding!(freeze,identity,smoke_rows)
  binding=freeze.fetch('completed_smoke_native_accuracy_receipt')
  rows=binding.fetch('actual_qualification_runs')
  raise 'TWO actual current-source independent qualifiers remain pending' unless
    binding['source_identity']==identity&&binding['qualification_gate_satisfied']==true&&rows.is_a?(Array)&&rows.size==2
  paths=[];summaries=[]
  rows.each do |r|
    refs=%w[mission summary analysis_driver_exit closed_guard final_review_manifest capture_driver_exit independent_review actual_admission_crosscheck].to_h do |key|
      path=IndependentFullDefault.pin!(r.fetch(key));paths<<path;[key,path]
    end
    raise 'Independent qualification mission differs from declared current pair' unless smoke_rows.any? do |s|
      File.realpath(s['path'])==File.realpath(refs['mission'])&&s['sha256']==checksum(refs['mission'])
    end
    raise 'Actual current qualifier driver/analysis nonzero' unless
      File.read(refs['capture_driver_exit']).strip=='0'&&File.read(refs['analysis_driver_exit']).strip=='0'
    closed=read_json(refs['closed_guard'])
    raise 'Independent current closed guard missing or failed' unless closed['closed_guard_pass']==true&&
      closed['source_identity']==identity&&closed['driver_exit']==0&&closed['SQL_opened']==false
    summary=read_json(refs['summary']);params=summary.fetch('actual_search_runtime_parameters')
    index=r.fetch('declared_smoke_start_index')
    raise 'Actual current depth10/source/normal-smoke parameters wrong' unless
      [4,5].include?(index)&&params['status']=='PASS'&&params['source_identity']==identity&&
      params['mode']=='smoke'&&params['smoke_waypoints']==2&&params['smoke_start_index']==index&&
      params['max_depth_m']==10.0&&params['min_confidence']==0.5
    raise 'Independent current declared-check qualification failed/unverified' unless
      summary['source_identity']==identity&&summary['all_declared_smoke_execution_and_person_checks_pass']==true&&
      summary['checks'].is_a?(Hash)&&
      ["actual_search_runtime_depth10_and_current_smoke_parameters", "all_saved_credited_empty_or_positive_PPMs_present", "raw14_required_topics_nonzero", "actual_smoke2_16_completed", "actualcapture_driver_exit0", "actual_route_view_order", "HistoryV2_received_contract_only_notwholeB3", "all_observed_mission_positive_arrays_have_PPMs", "all_saved_empty_and_positive_PPM_rawjoins", "all_view_normal_source_pose_dwell_gates", "raw_RGB_array_depth_at_every_credited_source", "every_logged_source_TF_matches_raw_image_time", "all_credited_Native_0_25m_0_10rad", "all_original_main_job_finalexits0", "actual_stopped_sidecar", "independent_actual7_restore", "CPP_no_unmatched_or_invalid_confirmed_tracks", "CPP_atleast_one_actual_default_person_match", "actual_confirmed_track_source_images", "stable_finite_map_marker_ID_snapshots"].all?{|key|summary['checks'][key]==true}&&summary['checks'].values.all?(true)&&
      summary['failed_or_unverified_checks']==[]&&summary['whole_project_acceptance_PASS']==false&&
      summary['E7_PASS']==false&&summary['complete_warehouse_coverage']==false
    native=summary.fetch('Native_credited')
    raise 'Current independent native/source/restoration bounds absent' unless
      native['count'].is_a?(Integer)&&native['count']>0&&
      native['maximum_xy_m'].is_a?(Numeric)&&native['maximum_xy_m'].between?(0,0.25)&&
      native['maximum_yaw_rad'].is_a?(Numeric)&&native['maximum_yaw_rad'].between?(0,0.10)&&
      summary.dig('actual_seven_restore','all_seven_restored')==true&&
      summary.dig('actual_stopped_sidecar','status')=='PASS'
    review=read_json(refs['independent_review'])
    review_flags=review.keys.grep(/\Aindependent_review_pass_for_declared_smoke2_.*16_views\z/)
    raise 'Final independent source qualification review failed/unverified' unless
      review['source_identity']==identity&&review_flags.size==1&&review[review_flags.first]==true&&
      review['checks'].is_a?(Hash)&&!review['checks'].empty?&&review['checks'].values.all?(true)
    admission=read_json(refs['actual_admission_crosscheck'])
    raise 'Actual cap10/NN/depth/image-timeTF admission crosscheck failed' unless
      admission['all_actual_admissions_have_real_NN_same_image_headers_timestamp_matched_depth_CPP_cap10_and_image_time_TF']==true
    manifest=read_json(refs['final_review_manifest'])
    %w[summary analysis_driver_exit closed_guard independent_review actual_admission_crosscheck].each do |key|
      raise 'Final independent review does not seal actual summary/closure/exit' unless
        qualification_manifest_pin?(manifest,refs[key],checksum(refs[key]))
    end
    summaries<<refs['summary']
  end
  raise 'Qualification independent audits alias one another' unless summaries.map{|p|File.realpath(p)}.uniq.size==2&&
    summaries.map{|p|[File.stat(p).dev,File.stat(p).ino]}.uniq.size==2
  {scope:'Two actual closed current16-view qualifiers with depth10/native/source/person subset audits; no full/E7 proof',
   source_identity:identity,actual_current_qualifiers:2,full_or_E7_PASS_claimed:false,
   artifacts:paths.uniq.sort.map{|path|artifact(path)}}
end
