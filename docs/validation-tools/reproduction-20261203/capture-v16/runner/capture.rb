#!/usr/bin/env ruby
# REVIEWABLE TEMPLATE: no code below has been used to launch a full run.
require 'json'
require 'yaml'
require 'digest'
require 'fileutils'
require 'open3'
require 'set'
require 'time'
require 'rexml/document'

PROJECT = '/MRTP/CSE180/src/CSE_180_Project'.freeze
WORKSPACE = '/MRTP/CSE180'.freeze
ROUTE_SHA = 'eef3f912a685eebd3a47612b3f5fe7a6c7d1c1579729643fd449b1acd422409b'.freeze
TOOLS = {
  'native' => ['/tmp/cse180-native-capture-v2-20261202/build/native_pose_capture',
               'docs/validation-tools/native_pose_capture.cpp'],
  'camera' => ['/tmp/cse180-camera-reliable-v5-20261202/build/source_image_capture',
               'docs/validation-tools/source_image_capture_v5.cpp'],
  'cohort' => ['/tmp/cse180-history-source-safety-v2/build/environment_history_probe',
               'docs/validation-tools/environment_history_probe.cpp'],
  'odom' => ['/tmp/cse180-validation-tools/odom_capture',
             'docs/validation-tools/odom_capture.cpp']
}.freeze
TOPICS = %w[/clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel
            /search/mission_status /people/detections /people/markers
            /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info].freeze
MAX_WALL = 21_600.0
COHORT_WALL = 1800.0
NATIVE_SOURCE_SHA = 'e84b8a6e0c76e8f66785c25261ef9fdb0a995e0ae148bc5897290448b257351f'.freeze
NATIVE_BINARY_SHA = 'a37dea4a333244b44e562dacd84c75e184550b04aacd7e9f5d3e5d86cd8cd0b6'.freeze
CAMERA_SOURCE_SHA = '2dd50ca11623a0669b6a11deae69bfe6d6b3186d2b858e4ed142f6195eb7998f'.freeze
CAMERA_BINARY_SHA = 'c679825a86a5d623e78e4c013f640044c68ee964bb9a03da743e0252f8631f0d'.freeze
ODOM_SOURCE_SHA = '0ddc6dece5b96b059dead39ec29dc4d61c6e3d4f381b3ff2f8f1f69d25886e24'.freeze
ODOM_BINARY_SHA = 'dd7f8734a06bb420e7b1cc10a063470adf33de050ce9d7b239dde8b419efbf9f'.freeze

class RunInterrupted < StandardError; end

def monotonic
  Process.clock_gettime(Process::CLOCK_MONOTONIC)
end

def read_json(path)
  JSON.parse(File.read(path))
end

def checksum(path)
  Digest::SHA256.file(path).hexdigest
end

def artifact(path)
  {path: path, bytes: File.size(path), sha256: checksum(path)}
end

def write_new(path, value)
  File.open(path, File::WRONLY | File::CREAT | File::EXCL, 0o600) do |file|
    file.write(JSON.pretty_generate(value) + "\n")
    file.flush
    file.fsync
  end
end

def process_token(pid)
  text = File.read("/proc/#{Integer(pid)}/stat")
  fields = text[(text.rindex(')') + 2)..].split
  uid = File.read("/proc/#{pid}/status").lines.find { |line| line.start_with?('Uid:') }.split[2].to_i
  {pid: Integer(pid), start: fields.fetch(19), state: fields.fetch(0), sid: fields.fetch(3).to_i, uid: uid}
rescue Errno::ENOENT, Errno::ESRCH
  nil
end

def verified_alive(token)
  current = process_token(token.fetch(:pid))
  current && current[:uid] == Process.euid && current[:state] != 'Z' &&
    current[:start] == token.fetch(:start)
end

def contains_bytes(path, value)
  carry = ''.b
  File.open(path, 'rb') do |file|
    while (chunk = file.read(65_536))
      combined = carry + chunk
      return true if combined.include?(value.b)
      carry = combined.byteslice(-[combined.bytesize, value.bytesize].min, value.bytesize)
    end
  end
  false
end

def native_v2_identity!(metadata, identity)
  raise 'Native v2 protocol/context/source/binary mismatch' unless metadata['collector_protocol_version'] == 2 &&
    metadata['source_context_identity'] == identity && metadata['collector_source_sha256'] == NATIVE_SOURCE_SHA &&
    metadata['collector_binary_sha256'] == NATIVE_BINARY_SHA
  true
end

def current_identity
  output, status = Open3.capture2('ruby', File.join(PROJECT, 'scripts/acceptance-results.rb'), '--identity')
  raise 'Cannot compute production identity' unless status.success?
  output.strip
end

def latest_native_clock(path)
  # During recording the final JSONL line can still be in flight. Use only a
  # complete row; the final verifier rejects every malformed completed row.
  File.foreach(path).to_a.reverse_each do |line|
    begin
      return Integer(JSON.parse(line).fetch('arrival_clock_ns'))
    rescue JSON::ParserError
      next
    end
  end
  nil
end

def completed_mission!(mission, identity, mode, waypoints, views)
  raise 'Wrong mission identity/schema/mode' unless mission['schema_version'] == 1 &&
    mission['source_identity'] == identity && mission['mode'] == mode
  raise 'Mission did not complete all requested views' unless mission['status'] == 'completed' &&
    mission['waypoints_required'] == waypoints && mission['views_required'] == views &&
    mission['views_completed'] == views
  raise 'Home/stopped/cleanup evidence failed' unless mission['home_recorded'] == true && mission['home_epoch_valid'] == true &&
    mission['home_navigation_action_succeeded'] == true && mission['stopped'] == true &&
    %w[cancellation_responses_received worker_reaped nav2_parameters_restored].all? { |key| mission.dig('cleanup', key) == true }
  xy = mission.dig('return', 'xy_error')
  yaw = mission.dig('return', 'yaw_error')
  xy_limit = mission['home_xy_tolerance_m']
  yaw_limit = mission['home_yaw_tolerance_rad']
  raise 'Unknown/loosened/failed home gates' unless [xy, yaw, xy_limit, yaw_limit].all? { |v| v.is_a?(Numeric) && v.finite? } &&
    xy >= 0 && yaw >= 0 && xy_limit > 0 && xy_limit <= 0.25 && yaw_limit > 0 && yaw_limit <= 0.10 &&
    xy <= xy_limit && yaw <= yaw_limit
end

class OwnedJob
  attr_reader :name, :directory, :pid, :token, :began, :exit_status, :command
  def initialize(name, run, command)
    @name = name
    @directory = File.join(run, 'owners', name)
    @command = command
    @began = monotonic
    @pid = Process.spawn('bash', File.join(PROJECT, 'scripts/owned-session.sh'), @directory, '--', *command,
                         out: File.join(run, "#{name}.owner.log"), err: [:child, :out])
    token_deadline = monotonic + 2
    @token = process_token(@pid)
    while @token.nil? && monotonic < token_deadline
      sleep 0.01
      @token = process_token(@pid)
    end
    raise "Cannot record #{name} owner token" unless @token
    @exit_status = nil
    @root_token = nil
  end
  def poll
    return @exit_status unless @exit_status.nil?
    found = Process.waitpid2(@pid, Process::WNOHANG)
    @exit_status = found[1].exitstatus || 128 + found[1].termsig if found
    @exit_status
  end
  def alive?
    poll.nil? && verified_alive(@token)
  end
  def signal_root(signal)
    ready = File.join(@directory, 'session.ready')
    return false unless File.file?(ready)
    pid, start, = File.read(ready).split
    @root_token ||= {pid: Integer(pid), start: start}
    return false unless verified_alive(@root_token)
    File.open(File.join(@directory, 'driver-signals.tsv'), 'a') do |file|
      file.puts([Time.now.utc.iso8601(6), signal, @root_token[:pid], @root_token[:start]].join("\t"))
    end
    Process.kill(signal, @root_token[:pid])
    true
  rescue Errno::ESRCH
    false
  end
  def signal_owner(signal)
    return false unless verified_alive(@token)
    Process.kill(signal, @pid)
    true
  rescue Errno::ESRCH
    false
  end
  def wait_bounded(seconds)
    deadline = monotonic + seconds
    while alive? && monotonic < deadline
      sleep 0.2
    end
    !poll.nil?
  end
  def stop(signal = 'INT', grace = 30)
    return if !alive?
    signal_root(signal)
    return if wait_bounded(grace)
    # The tested helper owns descendants/session escapes by verified tokens.
    signal_owner('TERM')
    wait_bounded(45)
  end
  def report
    poll
    final = File.join(@directory, 'final.exit')
    survivors = File.join(@directory, 'live-survivor-count')
    {owner_pid: @pid, owner_start_ticks: @token[:start], command: @command,
     owner_process_exit: @exit_status,
     final_exit: File.file?(final) ? Integer(File.read(final)) : nil,
     live_survivors: File.file?(survivors) ? Integer(File.read(survivors)) : nil,
     owner_still_verified_alive: verified_alive(@token)}
  end
end

require_relative 'build-receipts'

# Installed artifact identity is separate from the executable's embedded CID.
# Root still reviews the running controller and its actual loaded-library map.
def reviewed_goal_checker!(freeze, prefix = File.join(WORKSPACE, 'install/search'),
  repository_xml = File.join(PROJECT, 'search/stable_goal_checker_plugin.xml'))
  raise 'Actual loaded goal checker/parameters not reviewed by root' unless
    freeze['goal_checker_runtime_reviewed_by_root'] == true
  expected = freeze.fetch('goal_checker_library_sha256')
  raise 'Require the actual frozen goal checker library SHA256' unless
    expected.is_a?(String) && expected.match?(/\A[0-9a-f]{64}\z/)
  library = File.join(prefix, 'lib/libstable_goal_checker.so')
  installed_xml = File.join(prefix, 'share/search/stable_goal_checker_plugin.xml')
  resource = File.join(prefix, 'share/ament_index/resource_index/nav2_core__pluginlib__plugin/search')
  [library, installed_xml, repository_xml, resource].each do |path|
    raise "Missing installed/repository goal checker artifact: #{path}" unless File.file?(path)
  end
  raise 'Installed goal checker library differs from reviewed hash/class' unless
    checksum(library) == expected && File.binread(library, 4) == "\x7fELF".b &&
    contains_bytes(library, 'search::StableGoalChecker')
  raise 'Installed/repository goal checker XML differs' unless checksum(installed_xml) == checksum(repository_xml)
  document = REXML::Document.new(File.read(installed_xml))
  libraries = REXML::XPath.match(document, '/library')
  classes = REXML::XPath.match(document, '/library/class')
  raise 'Goal checker XML library/class lookup changed' unless libraries.size == 1 && classes.size == 1 &&
    libraries.first.attributes['path'] == 'stable_goal_checker' &&
    classes.first.attributes['type'] == 'search::StableGoalChecker' &&
    classes.first.attributes['base_class_type'] == 'nav2_core::GoalChecker' &&
    [nil, 'search::StableGoalChecker'].include?(classes.first.attributes['name'])
  raise 'Wrong nav2_core pluginlib resource' unless File.readlines(resource).map(&:strip).reject(&:empty?) ==
    ['share/search/stable_goal_checker_plugin.xml']
  {library: artifact(library), installed_xml: artifact(installed_xml),
   repository_xml: artifact(repository_xml), pluginlib_resource: artifact(resource)}
end

# These checks read saved evidence only and run before any job is started.
def reviewed_smokes!(freeze, identity, primary_path)
  rows = freeze.fetch('completed_smoke_runs')
  raise 'Require exactly two declared completed smoke runs' unless rows.is_a?(Array) && rows.size == 2
  paths = rows.map do |row|
    path = row.fetch('path'); sha = row.fetch('sha256')
    raise 'Smoke path/hash must be actual absolute files' unless path.is_a?(String) && path.start_with?('/') &&
      File.file?(path) && sha.is_a?(String) && sha.match?(/\A[0-9a-f]{64}\z/) && checksum(path) == sha
    completed_mission!(read_json(path), identity, 'smoke', 2, 16)
    File.realpath(path)
  end
  raise 'Primary smoke absent from declared pair' unless paths.include?(File.realpath(primary_path))
  raise 'Smoke evidence aliases the same run/file' unless paths.uniq.size == 2 &&
    paths.map { |path| [File.stat(path).dev, File.stat(path).ino] }.uniq.size == 2 &&
    rows.map { |row| row.fetch('sha256') }.uniq.size == 2
  rows
end

def reviewed_scenario!(freeze, catalog_path)
  catalog = read_json(catalog_path)
  id = freeze.fetch('scenario_id')
  raise 'Unsupported or changed validation scenario/catalog' unless
    id == 'default-world' &&
    catalog['validation_protocol_version'] == 2 && freeze['scenario_catalog_version'] == 2 &&
    freeze['scenario_catalog_sha256'] == checksum(catalog_path) &&
    catalog.fetch('scenarios').any? { |row| row['id'] == id }
  raise 'World/fixture state not actually reviewed by root' unless freeze['world_fixture_state_reviewed_by_root'] == true
  if id == 'default-world'
    raise 'Default world not reviewed' unless freeze['default_world_reviewed_by_root'] == true
  else
    raise 'Combined fixture/legitimate second start not reviewed' unless
      freeze['combined_fixture_visibility_reviewed_by_root'] == true &&
      freeze['legitimate_second_start_reviewed_by_root'] == true
  end
  id
end

def camera_v4_accounting!(metadata)
  ints = %w[future_rgb_deferred_received future_rgb_pending_at_finish future_rgb_retained_after_finalization
            rgb_shared_high_water_frames rgb_shared_high_water_bytes]
  raise 'Invalid v4 accounting fields' unless ints.all? { |key| metadata[key].is_a?(Integer) && metadata[key] >= 0 }
  decisions = metadata['future_rgb_decisions']
  raise 'Unresolved/unaccounted future RGB' unless decisions.is_a?(Hash) &&
    decisions.values.all? { |value| value.is_a?(Integer) && value >= 0 } &&
    metadata['future_rgb_outcomes_accounted'] == true &&
    metadata['future_rgb_deferred_received'] == decisions.values.sum &&
    metadata['future_rgb_pending_at_finish'] == 0 && metadata['future_rgb_retained_after_finalization'] == 0 &&
    metadata['rgb_shared_high_water_frames'] <= 160 && metadata['rgb_shared_high_water_bytes'] <= 67_108_864
end

# V5 preserves every v4 source/future-accounting gate and adds actual transport
# readback. RMW default deadlines/liveliness may resolve differently; retain
# them verbatim rather than requiring raw requested/actual objects identical.
def camera_v5_accounting!(metadata)
  camera_v4_accounting!(metadata)
  qos = metadata.fetch('RGB_subscription_qos')
  raise 'V5 actual RGB QoS source missing' unless qos['actual_source'] == 'rclcpp::SubscriptionBase::get_actual_qos'
  expected = {'history'=>'keep_last', 'history_policy'=>1, 'depth'=>50,
              'reliability'=>'reliable', 'reliability_policy'=>1,
              'durability'=>'volatile', 'durability_policy'=>2}
  raise 'V5 actual/requested reliable RGB50 differs' unless %w[requested actual].all? do |role|
    qos[role].is_a?(Hash) && expected.all? { |key, value| qos[role][key] == value }
  end
  true
end

# Closed metadata only. Counts do not prove per-source delivery or continuity.
def compressed_sqlite_file_profile!(bag)
  raise 'Wrong bag storage' unless bag['storage_identifier'] == 'sqlite3'
  # Installed Jazzy0.26.11 writes canonical FILE; CLI uses lowercase file.
  raise 'Wrong bag compression profile' unless %w[file FILE].include?(bag['compression_mode']) && bag['compression_format'] == 'zstd'
  paths = bag.fetch('relative_file_paths')
  raise 'Wrong file-compressed suffix' unless paths.is_a?(Array) && !paths.empty? && paths.all? { |p| p.is_a?(String) && p.end_with?('.db3.zstd') } && paths.uniq.size == paths.size
  # Installed metadata keeps original .db3 names in files[].path while the
  # canonical recorded artifacts in relative_file_paths end .db3.zstd.
  rows = bag.fetch('files')
  raise 'Missing/invalid compressed file records' unless rows.is_a?(Array) && rows.size == paths.size
  names = rows.map { |r| r.fetch('path') }
  raise 'Invalid compressed file record names' unless names.all? { |p| p.is_a?(String) && (p.end_with?('.db3') || p.end_with?('.db3.zstd')) }
  normalized = names.map { |p| p.delete_suffix('.zstd') }
  raise 'Compressed file records do not match artifacts' unless normalized.uniq.size == normalized.size && normalized.sort == paths.map { |p| p.delete_suffix('.zstd') }.sort
  true
end

def raw_image_bag_profile!(bag)
  compressed_sqlite_file_profile!(bag)
  counts = bag.fetch('topics_with_message_count').to_h { |row| [row.fetch('topic_metadata').fetch('name'), row.fetch('message_count')] }
  raise 'Missing bag topics/messages' unless TOPICS.all? { |topic| counts.fetch(topic, 0) > 0 }
  true
end

require_relative 'description-guards'
require_relative 'history-close'
require_relative 'default-context'
require_relative 'postterminal-checks'
require_relative 'terminal-capture'
require_relative 'qualification-guards'

# Do not run this template until the simulator owner supplies the passing smoke
# and explicit source-freeze record described in README.md.
unless ARGV.size == 5 && ARGV[0] == '--root-reviewed-gazebo-full-default-independent'
  abort 'Usage: run.sh --root-reviewed-gazebo-full-default-independent NEW_ABSOLUTE_RUN SMOKE.json DETECTOR_OWNER_DIR FREEZE.json'
end
_, run, smoke_path, detector_owner, freeze_path = ARGV
[run, smoke_path, detector_owner, freeze_path].each { |path| raise 'Require absolute paths' unless path.start_with?('/') }
raise 'Never reuse a run directory' if File.exist?(run)
freeze = read_json(freeze_path)
build_run, identity = reviewed_build_identity!(freeze)
raise 'Production source changed since build' unless current_identity == identity
raise 'Compiled marker differs' unless File.read(File.join(WORKSPACE, 'build/search/source_identity.cpp')).include?(identity)
search_binary = File.join(WORKSPACE, 'install/search/lib/search/search')
raise 'Actual search executable lacks expected compiled identity' unless contains_bytes(search_binary, identity)
raise 'Route is no longer the reviewed 74-stop route' unless checksum(File.join(PROJECT, 'search/include/search/coverage_plan.hpp')) == ROUTE_SHA
smoke = read_json(smoke_path)
completed_mission!(smoke, identity, 'smoke', 2, 16)
raise 'Missing explicit reviewed source freeze/truth separation' unless freeze['source_frozen'] == true &&
  freeze['person_truth_stays_validation_only'] == true && freeze['production_identity'] == identity &&
  freeze['route_waypoints'] == 74 && freeze['route_views'] == 592
smoke_reviews = reviewed_smokes!(freeze, identity, smoke_path)
frozen_qualification_binding = reviewed_qualification_binding!(freeze, identity, smoke_reviews)
scenario_catalog = File.join(PROJECT, 'docs/scenarios.json')
scenario_id = reviewed_scenario!(freeze, scenario_catalog)
reviewed_freeze_hash = checksum(freeze_path)
frozen_goal_checker = reviewed_goal_checker!(freeze)
frozen_localization_description = reviewed_localization_description!(freeze, identity)
frozen_independent_context = reviewed_independent_default_context!(freeze, identity, detector_owner)
raise 'Wrong detector source context' unless File.read(File.join(detector_owner, 'source-context.txt')).strip == identity
raise 'Persistent detector owner already ended' if File.exist?(File.join(detector_owner, 'detector.exit'))
detector_record = read_json(File.join(detector_owner, 'detector-process.json'))
detector_token = {pid: detector_record.fetch('pid'), start: detector_record.fetch('start_ticks')}
raise 'Persistent detector PID/start token changed' unless verified_alive(detector_token)
processes = Dir.glob('/proc/[0-9]*/cmdline').filter_map do |path|
  begin
    pid = Integer(path.split('/')[2]); args = File.binread(path).split("\0")
    [pid, args] if args.any? { |arg| arg.end_with?('/lib/search/search') || arg.end_with?('/lib/detector/detector') }
  rescue Errno::ENOENT, Errno::ESRCH
    nil
  end
end
raise 'Another search is running' if processes.any? { |_, args| args.any? { |arg| arg.end_with?('/lib/search/search') } }
raise 'Detector ownership is ambiguous' unless processes.select { |_, args| args.any? { |arg| arg.end_with?('/lib/detector/detector') } }.map(&:first) == [detector_token[:pid]]
TOOLS.each_value do |binary, source|
  raise "Missing/stale collector #{binary}" unless File.executable?(binary) && contains_bytes(binary, checksum(File.join(PROJECT, source)))
end
raise 'Reviewed v2 native source/binary differs' unless checksum(File.join(PROJECT, TOOLS['native'][1])) == NATIVE_SOURCE_SHA &&
  checksum(TOOLS['native'][0]) == NATIVE_BINARY_SHA && contains_bytes(TOOLS['native'][0], NATIVE_SOURCE_SHA)
raise 'Reviewed v5 camera source/binary differs' unless checksum(File.join(PROJECT, TOOLS['camera'][1])) == CAMERA_SOURCE_SHA && checksum(TOOLS['camera'][0]) == CAMERA_BINARY_SHA
raise 'Reviewed stopped-odom source/binary differs' unless checksum(File.join(PROJECT, TOOLS['odom'][1])) == ODOM_SOURCE_SHA && checksum(TOOLS['odom'][0]) == ODOM_BINARY_SHA
frozen_tool_hashes = TOOLS.transform_values do |binary, source|
  {binary_sha256: checksum(binary), source_sha256: checksum(File.join(PROJECT, source))}
end
perception_hashes = %w[search/src/perception.cpp search/include/search/perception.hpp].to_h do |relative|
  [relative, checksum(File.join(PROJECT, relative))]
end
# Serialize only this capture driver. It never owns the existing world/detector/RViz.
lock = File.open('/tmp/cse180-full-default-capture.lock', 'w')
raise 'Another full capture driver owns the lock' unless lock.flock(File::LOCK_EX | File::LOCK_NB)
FileUtils.mkdir_p(File.dirname(run))
Dir.mkdir(run, 0o700)
Dir.mkdir(File.join(run, 'owners'), 0o700)
File.write(File.join(run, 'source-identity.txt'), identity + "\n")
qos = File.join(__dir__, 'bag-qos.yaml')
compression_profile_path = File.join(__dir__, 'compression-profile.json')
compression_profile = read_json(compression_profile_path)
compression_profile_sha = checksum(compression_profile_path)
compression_artifacts = compression_profile.fetch('artifacts')
compression_artifacts.each do |row|
  raise 'Reviewed compression plugin/CLI artifact differs' unless checksum(row.fetch('path')) == row.fetch('sha256')
end
source_files = [*smoke_reviews.map { |row| row.fetch('path') }, scenario_catalog, freeze_path, File.join(detector_owner, 'source-context.txt'),
                File.join(detector_owner, 'detector-process.json'),
                *freeze.fetch('build_receipt_files').map { |row| row.fetch('path') },
                File.join(PROJECT, 'scripts/owned-session.sh'), File.join(PROJECT, 'scripts/run-mission.sh'),
                File.join(PROJECT, 'search/config/warehouse.yaml'), '/tmp/cse180-validation/runtime-env.bash',
                File.join(WORKSPACE, 'build/search/source_identity.cpp'), search_binary,
                __FILE__, File.join(__dir__, 'run.sh'), qos, compression_profile_path, *compression_artifacts.map { |row| row.fetch('path') }]
source_files += frozen_goal_checker.values.map { |row| row.fetch(:path) }
source_files += frozen_localization_description.fetch(:artifacts).map { |row| row.fetch(:path) }
source_files << File.join(__dir__, 'description-guards.rb')
source_files << File.join(__dir__, 'default-context.rb')
source_files << File.join(__dir__, 'postterminal-checks.rb')
source_files << File.join(__dir__, 'terminal-capture.rb')
source_files += frozen_independent_context.fetch(:artifacts).map { |row| row.fetch(:path) }
source_files += frozen_qualification_binding.fetch(:artifacts).map { |row| row.fetch(:path) }
source_files += %w[build-receipts.rb qualification-guards.rb fresh-runtime.rb current-basic-case.rb].map { |name| File.join(__dir__, name) }
source_files += TOOLS.values.flat_map { |binary, source| [binary, File.join(PROJECT, source)] }
write_new(File.join(run, 'protocol.json'), {
  protocol: 'Independent DEFAULT-only full warehouse 74/592 capture v16/current-depth10 lineage; E7_FAILED_OR_PENDING retained; initializer/calibrated-description static pins; canonical FILE metadata; raw RGB/depth/calibration + file-zstd; native v2; camera v5; template requires root review',
  capture_plan_id: 'full-default74-depth10-evidence-v16', collection_independent_of_E7_success: true,
  E7_coverage_status: 'FAILED_OR_PENDING_RETAINED_NO_PASS', independent_fresh_context: frozen_independent_context,
  scenario_id: scenario_id, scenario_catalog_version: 2, scenario_catalog_sha256: checksum(scenario_catalog),
  world_fixture_review: freeze.slice('world_fixture_state_reviewed_by_root', 'default_world_reviewed_by_root',
    'combined_fixture_visibility_reviewed_by_root', 'legitimate_second_start_reviewed_by_root'),
  completed_smoke_runs: smoke_reviews, current_qualification_binding: frozen_qualification_binding, scenario_truth_passed_to_production: false,
  installed_goal_checker_artifacts: frozen_goal_checker,
  localization_description_artifacts: frozen_localization_description,
  goal_checker_runtime_reviewed_by_root: true, loaded_goal_checker_mapping_verified_by_driver: false,
  scenario_scoring_visibility_and_second_home_separation_verified_by_driver: false,
  production_identity: identity, reviewed_build_run: build_run, mode: 'full', route_waypoints: 74, views: 592,
  starts_before_motion: true, world_fixture_state_reviewed_by_root: true,
  representative_cohort: {duration_wall_sec: 1800, warmup_sim_sec: 7, require_motion: true,
                          whole_mission_B3_claimed: false, interrupted_cohort_must_remain_nonpassing: true},
  native_collector_protocol_version: 2,
  native_capture_wall_sec: MAX_WALL, camera_capture_wall_sec: MAX_WALL,
  camera_protocol_version: 5, camera_warmup_sim_sec: 7, camera_prerequisite_positive_detection: false,
  post_terminal_stopped_odometry_wall_sec: 10, post_terminal_actual_seven_value_controller_readback_required: true,
  terminal_aware_native_camera_retirement_bound_wall_sec: 35,
  camera_positive_only: true, camera_maximum_images: 10_000, camera_maximum_bytes: 2_147_483_648,
  topics: TOPICS, raw_rgb_depth_camera_info_recorded: true, bag_compression: compression_profile, bag_split_bytes: 1_073_741_824, bag_split_sim_sec: 900,
  terminal_policy: 'Retain bag tail and bounded finalization; completed/unknown missions wait actual1800wall cohort deadline; closed failed/cancelled missions may intentionally TERM partial; no invented completion.',
  external_world_detector_and_RViz_owned_by_this_driver: false,
  source_and_binary_artifacts: source_files.uniq.map { |path| artifact(path) },
  collector_hashes_frozen_at_start: frozen_tool_hashes, perception_hashes_frozen_at_start: perception_hashes,
  final_acceptance_pass_claimed: false
})

jobs = {}
interrupted = nil
reason = nil
mission_rc = nil
history_closure_receipt = nil
post_terminal_observer_errors = []
began = monotonic
last_progress = -60.0
Signal.trap('INT') { interrupted ||= 'INT' }
Signal.trap('TERM') { interrupted ||= 'TERM' }
progress = lambda do
  elapsed = monotonic - began
  next unless elapsed - last_progress >= 60
  last_progress = elapsed
  pairs = Set.new
  event_path = File.join(run, 'mission.json.events.jsonl')
  if File.file?(event_path)
    File.foreach(event_path) do |line|
      begin
        event = JSON.parse(line)
        pairs << [event['waypoint'], event['heading']] if event['event'] == 'view_completed'
      rescue JSON::ParserError
        # A currently appended final line is retried at the next progress tick.
      end
    end
  end
  frames = File.join(run, 'camera/frames.jsonl')
  native = File.join(run, 'native-poses.jsonl')
  row = {utc: Time.now.utc.iso8601, wall_elapsed_sec: elapsed,
         completed_view_event_pairs: pairs.size, requested_views: 592,
         native_bytes: File.file?(native) ? File.size(native) : 0,
         positive_source_images: File.file?(frames) ? File.foreach(frames).count : 0,
         job_exits: jobs.transform_values(&:poll), mission_rc: mission_rc}
  File.open(File.join(run, 'progress.jsonl'), 'a') { |file| file.puts(JSON.generate(row)) }
  puts "#{row[:utc]} #{elapsed.round}s: #{pairs.size}/592 view events, #{row[:positive_source_images]} positive images, #{row[:native_bytes]} native bytes"
  $stdout.flush
end
wait_for = lambda do |seconds, description, &condition|
  deadline = monotonic + seconds
  until condition.call
    raise RunInterrupted, interrupted if interrupted
    raise "Timeout: #{description}" if monotonic >= deadline
    raise 'Persistent detector lost' unless verified_alive(detector_token)
    progress.call
    sleep 0.2
  end
end
start = lambda do |name, command|
  jobs[name] = OwnedJob.new(name, run, command)
end
mission_path = File.join(run, 'mission.json')
base_args = ['--ros-args', '-p', 'use_sim_time:=true', '-p', "source_identity:=#{identity}"]

begin
  start.call('bag', ['ros2', 'bag', 'record', '--use-sim-time', '--node-name', 'warehouse_full_raw_recorder',
    '--disable-keyboard-controls', '--storage', 'sqlite3', '--compression-mode', 'file',
    '--compression-format', 'zstd', '--compression-threads', '1', '--compression-queue-size', '2',
    '--qos-profile-overrides-path', qos,
    '--max-bag-size', '1073741824', '--max-bag-duration', '900', '--max-cache-size', '16777216',
    '--output', File.join(run, 'raw-bag'), '--topics', *TOPICS])
  wait_for.call(60, 'bag subscriptions') do
    path = File.join(jobs['bag'].directory, 'launch.log')
    jobs['bag'].alive? && File.file?(path) && %w[/clock /scan /tf /map /tf_static /people/detections /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info].all? do |topic|
      File.read(path).include?("Subscribed to topic '#{topic}'")
    end
  end
  start.call('native', [TOOLS['native'][0], *base_args, '-p', 'acknowledge_gazebo_validation:=true',
    '-p', "output_path:=#{run}/native-poses.jsonl", '-p', "metadata_path:=#{run}/native-poses.meta.json",
    '-p', "mission_result_path:=#{mission_path}", '-p', 'duration_wall_sec:=21600.0'])
  wait_for.call(45, 'native readiness') do
    path = File.join(jobs['native'].directory, 'launch.log')
    jobs['native'].alive? && File.file?(path) && File.read(path).include?('Capture ready: clock progressing and valid native turtlebot4 received.')
  end
  start.call('cohort', [TOOLS['cohort'][0], *base_args, '-r', '__node:=warehouse_full_source_safety_v2',
    '-p', 'duration_wall_sec:=1800.0', '-p', 'warmup_sim_sec:=7.0', '-p', 'require_motion:=true',
    '-p', "output_path:=#{run}/source-safety-v2.json"])
  start.call('camera', [TOOLS['camera'][0], *base_args, '-r', '__node:=warehouse_full_source_images',
    '-p', 'acknowledge_validation:=true', '-p', "output_directory:=#{run}/camera",
    '-p', 'capture_empty_arrays:=false', '-p', 'warmup_sim_sec:=7.0', '-p', 'maximum_images:=10000',
    '-p', 'maximum_capture_bytes:=2147483648', '-p', 'duration_wall_sec:=21600.0',
    '-p', "mission_result_path:=#{mission_path}"])
  wait_for.call(45, 'source-image recorder armed') do
    path = File.join(jobs['camera'].directory, 'launch.log')
    jobs['camera'].alive? && File.file?(path) && File.read(path).include?('Source-image recorder armed;')
  end
  # Constructor arming and read-only graph confirmation prove the declared
  # subscribers exist. Positive-only recording may correctly have zero images
  # here: do not require a person to be visible before mission motion.
  subscriptions_log = File.join(run, 'camera-armed-subscriptions.txt')
  subscriptions_ok = system('timeout', '--signal=TERM', '--kill-after=2', '30', 'ros2', 'node', 'info',
                            '/warehouse_full_source_images', out: subscriptions_log, err: [:child, :out])
  subscriptions = File.read(subscriptions_log)
  raise 'Camera subscription graph not confirmed' unless subscriptions_ok &&
    ['/clock: rosgraph_msgs/msg/Clock', '/rgbd_camera/image: sensor_msgs/msg/Image',
     '/people/detections: vision_msgs/msg/Detection2DArray'].all? { |line| subscriptions.include?(line) }
  # A successful parameter reply proves the observer executor is active. This
  # read-only CLI does not start motion or demand a positive detection.
  parameter_log = File.join(run, 'cohort-armed-parameter.txt')
  parameter_ok = system('timeout', '--signal=TERM', '--kill-after=2', '30', 'ros2', 'param', 'get',
                        '/warehouse_full_source_safety_v2', 'use_sim_time', out: parameter_log, err: [:child, :out])
  raise 'Cohort executor not confirmed armed' unless parameter_ok && File.read(parameter_log).match?(/\btrue\b/i)
  native_path = File.join(run, 'native-poses.jsonl')
  armed_clock = latest_native_clock(native_path) or raise 'No complete native clock row at observer arming'
  wait_for.call(120, 'seven simulated seconds after cohort arming') do
    last = latest_native_clock(native_path)
    last && last >= armed_clock + 7_000_000_000
  end
  raise 'Source changed before motion' unless current_identity == identity && verified_alive(detector_token)
  raise 'Initializer/description/review artifacts changed before motion' unless
    reviewed_localization_description!(freeze, identity) == frozen_localization_description
  raise 'Independent full-default current context changed before motion' unless
    reviewed_independent_default_context!(freeze, identity, detector_owner) == frozen_independent_context
  start.call('mission', ['bash', File.join(PROJECT, 'scripts/run-mission.sh'), 'full', mission_path])
  wait_for.call(30, 'actual current Search depth10 startup configuration') do
    log = mission_path + '.mission.log'
    File.file?(log) && File.read(log).include?('usable depth=0.3..10.0m')
  end
  while jobs['mission'].alive?
    raise RunInterrupted, interrupted if interrupted
    raise 'Six-hour capture deadline reached' if monotonic - began >= MAX_WALL
    raise 'Persistent detector lost' unless verified_alive(detector_token)
    %w[bag native camera].each do |name|
      next if jobs[name].alive?
      # History is deliberately absent: its real1800wall completion is normal
      # while the full mission continues; final history metadata remains strict.
      report = jobs[name].report
      raise "Critical full-run recorder #{name} owner failed/premature" unless
        report[:owner_process_exit] == 0 && report[:final_exit] == 0 &&
        report[:live_survivors] == 0 && !report[:owner_still_verified_alive]
      raise 'Raw bag may not retire before mission owner' if name == 'bag'
      metadata_path = name == 'native' ? File.join(run,'native-poses.meta.json') : File.join(run,'camera/manifest.json')
      actual_terminal = read_json(mission_path)
      FullTerminalCapture.valid!(name,report[:final_exit],actual_terminal,read_json(metadata_path),run,identity)
      write_new(File.join(run,"terminal-capture-#{name}.json"),
        {matching_terminal_capture: true, collector: name, actual_exit: report[:final_exit],
         mission_status: actual_terminal['status'], mission_sha256: checksum(mission_path),
         capture_metadata_sha256: checksum(metadata_path), owner_report: report,
         maximum_mission_retirement_wait_wall_sec: 35, acceptance_PASS_claimed: false})
      raise 'Mission owner failed to retire within35wall after matching terminal capture' unless jobs['mission'].wait_bounded(35)
      break
    end
    progress.call
    sleep 0.5
  end
  mission_rc = jobs['mission'].poll
rescue RunInterrupted => error
  reason = "driver_interrupted_#{error.message}"
rescue StandardError => error
  reason = error.message
ensure
  # Stop only jobs this invocation created. Existing world, detector and RViz
  # are deliberately absent from this collection and signal list.
  Signal.trap('INT', 'IGNORE')
  Signal.trap('TERM', 'IGNORE')
  if jobs['mission']&.alive?
    jobs['mission'].signal_owner('TERM')
    jobs['mission'].wait_bounded(45)
  end
  mission_rc ||= jobs['mission']&.poll
  # Read-only independent evidence after the owned mission process retired.
  # Failure here is recorded and never skips the remaining owned-job cleanup.
  begin
    raise 'Mission owner/terminal unavailable for post-terminal observers' unless
      jobs['mission'] && !jobs['mission'].alive? && File.file?(mission_path)
    actual_terminal = read_json(mission_path)
    raise 'Wrong current terminal context for post-terminal observers' unless
      actual_terminal['source_identity'] == identity && actual_terminal['mode'] == 'full' &&
      %w[completed failed cancelled].include?(actual_terminal['status'])
    start.call('stopped-odom', [TOOLS['odom'][0], *base_args,
      '-p', "output_path:=#{run}/stopped-odom.json", '-p', 'duration_wall_sec:=10.0'])
    stopped_job = jobs.fetch('stopped-odom')
    stopped_job.stop('INT', 15) unless stopped_job.wait_bounded(35)
    command = ['timeout','--signal=TERM','--kill-after=3','45','ros2','param','dump','/controller_server']
    dump_started = monotonic
    system(*command, out: File.join(run,'controller-after.yaml'), err: File.join(run,'controller-after.stderr'))
    dump_status = $?
    dump_exit = dump_status && (dump_status.exitstatus || 128 + dump_status.termsig)
    write_new(File.join(run,'controller-after.command.json'),
      {command: command, actual_exit: dump_exit, wall_sec: monotonic - dump_started,
       source_identity: identity, mission_owner_closed_before_readback: true})
    raise 'Actual post-terminal controller dump failed' unless dump_exit == 0
    events_path = mission_path + '.events.jsonl'
    receipt = FullPostTerminal.restoration(actual_terminal,
      File.readlines(events_path).map { |line| JSON.parse(line) },
      YAML.safe_load(File.read(File.join(run,'controller-after.yaml'))), identity,
      {mission: checksum(mission_path), events: checksum(events_path),
       dump: checksum(File.join(run,'controller-after.yaml')), command_exit: dump_exit})
    write_new(File.join(run,'parameter-restoration-check.json'),receipt)
  rescue StandardError => error
    post_terminal_observer_errors << error.message
  end
  %w[native camera].each do |name|
    job = jobs[name]
    next unless job
    job.stop('INT', 90) if job.alive? && !job.wait_bounded(30)
  end
  cohort = jobs['cohort']
  if cohort
    terminal_for_history = {}
    if jobs['mission'] && !jobs['mission'].alive? && File.file?(mission_path)
      begin
        actual_terminal = read_json(mission_path)
        if actual_terminal['schema_version'] == 1 && actual_terminal['source_identity'] == identity &&
           actual_terminal['mode'] == 'full' && %w[completed failed cancelled].include?(actual_terminal['status'])
          terminal_for_history = {status: actual_terminal['status'], path: mission_path,
            sha256: checksum(mission_path), source_identity: identity, mission_owner_closed_before_read: true}
        end
      rescue JSON::ParserError
        # Missing/invalid terminal data never permits an early-success claim.
      end
    end
    history_closure_receipt = FullHistoryClosure.close(cohort,
      minimum_wall_sec: COHORT_WALL, progress: progress, interrupted: -> { interrupted },
      mission_terminal_status: terminal_for_history[:status])
    history_closure_receipt[:actual_mission_terminal_evidence] = terminal_for_history
    write_new(File.join(run, 'history-closure.json'), history_closure_receipt)
  end
  sleep 5 if jobs['bag']&.alive? && File.file?(mission_path)
  jobs['bag']&.stop('INT', 90)
  jobs.each_value { |job| job.stop('INT', 15) if job.alive? }
  reports = jobs.transform_values(&:report)
  write_new(File.join(run, 'driver-job-exits.json'), reports)
  reports.each { |name, report| write_new(File.join(run, "#{name}.exit.json"), report) }
  File.write(File.join(run, 'mission.exit'), mission_rc.nil? ? "unobserved\n" : "#{mission_rc}\n")
end

# Offline artifact verification. Failures are recorded without rewriting a
# collector's own pass/interrupted flags or turning failed missions into PASS.
checks = {}
errors = []
check = lambda do |name, &block|
  begin
    checks[name] = block.call
  rescue StandardError => error
    checks[name] = false
    errors << {check: name, error: error.message}
  end
end
mission = nil
check.call('source_identity_unchanged') { raise 'Source changed during run' unless current_identity == identity; true }
check.call('collector_sources_and_binaries_unchanged') do
  TOOLS.each do |name, (binary, source)|
    frozen = frozen_tool_hashes.fetch(name)
    raise "#{name} source/binary changed during run" unless checksum(binary) == frozen[:binary_sha256] &&
      checksum(File.join(PROJECT, source)) == frozen[:source_sha256]
  end
  perception_hashes.each { |source, sha| raise 'Perception source changed' unless checksum(File.join(PROJECT, source)) == sha }
  true
end
check.call('compression_profile_artifacts_unchanged') do
  raise 'Compression profile changed' unless checksum(compression_profile_path) == compression_profile_sha
  compression_artifacts.each { |row| raise 'Compression plugin/CLI changed' unless checksum(row.fetch('path')) == row.fetch('sha256') }
  true
end
check.call('installed_goal_checker_artifacts_unchanged') do
  frozen_goal_checker.each_value do |row|
    raise 'Installed/repository goal checker artifact changed during run' unless checksum(row.fetch(:path)) == row.fetch(:sha256)
  end
  true
end
check.call('initializer_description_upstream_and_saved_world_review_unchanged') do
  raise 'Initializer/description/current-world review artifacts changed during run' unless
    reviewed_localization_description!(freeze, identity) == frozen_localization_description
  true
end
check.call('reviewed_smoke_and_scenario_context_unchanged') do
  raise 'Reviewed freeze changed during run' unless checksum(freeze_path) == reviewed_freeze_hash
  reviewed_smokes!(freeze, identity, smoke_path)
  reviewed_scenario!(freeze, scenario_catalog)
  true
end
check.call('independent_full_default_context_artifacts_unchanged') do
  (frozen_independent_context.fetch(:artifacts) + frozen_qualification_binding.fetch(:artifacts)).each do |row|
    raise 'Independent full-default prerequisite artifact changed during run' unless checksum(row.fetch(:path)) == row.fetch(:sha256)
  end
  true
end
check.call('actual_effective_depth10_startup') do
  raise 'Actual Search startup maxdepth10 missing' unless File.read(mission_path + '.mission.log').include?('usable depth=0.3..10.0m')
  true
end
check.call('persistent_detector_preserved') { raise 'Persistent detector changed' unless verified_alive(detector_token); true }
check.call('actual_post_terminal_seven_parameter_readback') do
  command = read_json(File.join(run,'controller-after.command.json'))
  saved = read_json(File.join(run,'parameter-restoration-check.json'))
  raise 'Controller readback command failed or evidence missing' unless command['actual_exit'] == 0 &&
    command['source_identity'] == identity && saved['source_identity'] == identity && saved['all_seven_restored'] == true &&
    saved['actual_dump_command_exit'] == 0 && saved['mission_sha256'] == checksum(mission_path) &&
    saved['events_sha256'] == checksum(mission_path + '.events.jsonl') &&
    saved['dump_sha256'] == checksum(File.join(run,'controller-after.yaml')) &&
    saved.fetch('checks').size == 7 && saved.fetch('checks').values.all? { |row| row['matches'] == true && row['actual'] == row['expected'] }
  true
end
check.call('actual_post_terminal_ten_wall_stopped_odometry') do
  report = reports.fetch('stopped-odom')
  raise 'Post-terminal odometry owner/collector exit failed' unless report[:owner_process_exit] == 0 &&
    report[:final_exit] == 0 && report[:live_survivors] == 0 && !report[:owner_still_verified_alive]
  metadata = read_json(File.join(run,'stopped-odom.json'))
  raise 'Wrong stopped-odom collector source' unless metadata['collector_source_sha256'] == ODOM_SOURCE_SHA
  FullPostTerminal.stopped!(metadata,read_json(mission_path),identity)
end
check.call('mission') do
  mission = read_json(mission_path)
  completed_mission!(mission, identity, 'full', 74, 592)
  raise 'Mission process returned nonzero' unless mission_rc == 0
  true
end
check.call('native') do
  metadata = read_json(File.join(run, 'native-poses.meta.json'))
  native_v2_identity!(metadata, identity)
  raise 'Native recording incomplete or failed' unless metadata['recording_checks_pass'] && metadata['collection_completed'] && !metadata['interrupted'] && metadata['mission_interval_covered']
  path = File.join(run, 'native-poses.jsonl')
  raise 'Native raw hash/bytes mismatch' unless checksum(path) == metadata['output_sha256'] && File.size(path) == metadata['output_bytes']
  count = 0; first = nil; previous = nil
  File.foreach(path) do |line|
    row = JSON.parse(line); stamp = row.fetch('header').fetch('stamp')
    sec = Integer(stamp.fetch('sec')); nsec = Integer(stamp.fetch('nsec'))
    raise 'Invalid native nanosecond component' unless nsec >= 0 && nsec < 1_000_000_000
    time = sec * 1_000_000_000 + nsec
    raise 'Wrong/duplicate root or nonincreasing native time' unless row['pose'].size == 1 && row['pose'][0]['name'] == 'turtlebot4' &&
      row['pose'][0]['id'] == metadata['native_root_id'] && (previous.nil? || time > previous)
    first ||= time; previous = time; count += 1
  end
  terminal = mission || read_json(mission_path)
  raise 'Native count/coverage mismatch' unless count == metadata['recorded_samples'] && first <= terminal['start_sim_ns'] && previous >= terminal['end_sim_ns']
  true
end
check.call('camera') do
  metadata = read_json(File.join(run, 'camera/manifest.json'))
  raise 'Camera v5 protocol/warmup changed' unless metadata['recorder_protocol_version'] == 5 && metadata['warmup_sim_sec'] == 7 && metadata.dig('profile', 'warmup_sim_sec') == 7 && metadata['warmup_rgb_caching_active'] && metadata['rgb_dispositions_accounted']
  camera_v5_accounting!(metadata)
  raise 'Camera context/source mismatch' unless metadata['source_context_identity'] == identity && metadata['collector_source_sha256'] == checksum(File.join(PROJECT, TOOLS['camera'][1]))
  raise 'Camera recording incomplete/empty/budgeted/dropped' unless metadata['recording_only_pass'] && metadata['collection_completed'] && !metadata['interrupted'] && !metadata['budget_exhausted'] && metadata['dropped_by_reason'] == {} && metadata['matching_mission_terminal_seen'] && metadata.dig('profile', 'capture_empty_arrays') == false
  terminal = mission || read_json(mission_path)
  raise 'Camera observation interval/terminal mismatch' unless metadata['mission_result_path'] == mission_path &&
    metadata['mission_terminal_status'] == terminal['status'] && metadata['first_clock_ns'] <= terminal['start_sim_ns'] &&
    metadata['last_clock_ns'] >= terminal['end_sim_ns']
  raise 'Camera cutoff not crossed before motion' unless metadata['warmup_source_cutoff_ns'] <= terminal['start_sim_ns']
  raise 'Camera RGB accounting mismatch' unless metadata['rgb_dispositions'].values.sum == metadata['rgb_received']
  raise 'Camera excluded callback accounting mismatch' unless metadata['warmup_excluded_array_callbacks'] == metadata['warmup_excluded_empty_array_callbacks'] + metadata['warmup_excluded_nonempty_array_callbacks']
  count = 0; previous = nil; total_capture_bytes = 0
  File.foreach(File.join(run, 'camera/frames.jsonl')) do |line|
    row = JSON.parse(line); source = row.fetch('source_ns')
    raise 'Camera source headers/context mismatch' unless row['source_context_identity'] == identity && row['array_source_ns'] == source &&
      row['frame'] == row['array_frame'] && row['exact_header_match'] && row['capture_empty_arrays_policy'] == false &&
      !row['empty_detection_array'] && !row['boxes'].empty? && (previous.nil? || source > previous)
    raise 'Camera saved pre-cutoff/future source' unless source.is_a?(Integer) && source > 0 &&
      source >= metadata['warmup_source_cutoff_ns'] && row['saved_clock_ns'].is_a?(Integer) && row['saved_clock_ns'] >= source
    raise 'Box header changed' unless row['boxes'].all? { |box| box['source_ns'] == source && box['frame'] == row['frame'] }
    ppm = File.expand_path(row.fetch('file'), File.join(run, 'camera'))
    raise 'Camera file escaped output directory' unless ppm.start_with?(File.join(run, 'camera/images/'))
    raise 'Camera image hash/bytes mismatch' unless checksum(ppm) == row['ppm_sha256'] && File.size(ppm) == row['ppm_bytes']
    total_capture_bytes += row['ppm_bytes'] + line.bytesize
    previous = source; count += 1
  end
  raise 'Camera count/limits mismatch' unless count == metadata['captured_images'] && count > 0 && count <= 10_000 &&
    total_capture_bytes == metadata['capture_bytes'] && total_capture_bytes <= 2_147_483_648
  true
end
check.call('history_closure') do
  raise 'History closure missing/explicitly partial/unreaped' unless history_closure_receipt &&
    !history_closure_receipt[:partial_termination_requested] && !history_closure_receipt[:explicit_driver_interruption] &&
    !history_closure_receipt[:owner_still_alive] && history_closure_receipt[:cohort_exit_observed] == 0 &&
    history_closure_receipt[:collector_metadata_rewritten] == false && history_closure_receipt[:missing_counts_overridden] == false
  true
end
check.call('representative_source_cohort') do
  metadata = read_json(File.join(run, 'source-safety-v2.json'))
  raise 'Representative source cohort identity/protocol mismatch' unless metadata['source_identity'] == identity && metadata['source_safety_protocol_version'] == 2 && metadata['collector_source_sha256'] == checksum(File.join(PROJECT, TOOLS['cohort'][1]))
  raise 'Representative source cohort perception mismatch' unless metadata['perception_source_sha256'] == perception_hashes.fetch('search/src/perception.cpp') &&
    metadata['perception_header_sha256'] == perception_hashes.fetch('search/include/search/perception.hpp')
  raise 'Representative cohort partial/failed' unless metadata['collection_completed'] && !metadata['interrupted'] && metadata['collection_wall_sec'] >= COHORT_WALL && metadata['pass'] && metadata['a4_contract_pass'] && metadata['b3_motion_source_contract_pass']
  raise 'Representative scope changed' unless metadata['warmup_sim_sec'] == 7 && metadata['require_motion'] == true
  true
end
check.call('bag') do
  bag = YAML.safe_load(File.read(File.join(run, 'raw-bag/metadata.yaml')), aliases: false).fetch('rosbag2_bagfile_information')
  raw_image_bag_profile!(bag)
  counts = bag.fetch('topics_with_message_count').to_h { |row| [row.fetch('topic_metadata').fetch('name'), row.fetch('message_count')] }
  start = bag.fetch('starting_time').fetch('nanoseconds_since_epoch')
  finish = start + bag.fetch('duration').fetch('nanoseconds')
  terminal = mission || read_json(mission_path)
  raise 'Bag global interval does not cover mission' unless start <= terminal['start_sim_ns'] && finish >= terminal['end_sim_ns']
  bag.fetch('relative_file_paths').each do |relative|
    path = File.expand_path(relative, File.join(run, 'raw-bag'))
    raise 'Missing/empty bag part' unless path.start_with?(File.join(run, 'raw-bag/')) && File.file?(path) && File.size(path) > 0
  end
  write_new(File.join(run, 'bag-coverage.json'), {topic_counts: counts, global_start_ns: start, global_end_ns: finish,
    global_interval_covers_mission: true, compression_mode: bag.fetch('compression_mode'), compression_mode_normalized: 'file', compression_format: 'zstd', raw_rgb_depth_camera_info_recorded: true, individual_stream_continuity_verified: false})
  true
end
check.call('owned_cleanup') do
  raise 'Incomplete owned exits/survivors' unless reports.values.all? { |report| report[:owner_process_exit] && report[:live_survivors] == 0 && !report[:owner_still_verified_alive] }
  %w[native camera bag cohort].each { |name| raise "Nonzero #{name} process exit" unless reports.fetch(name)[:final_exit] == 0 }
  true
end
mission_ok = checks['mission'] == true
capture_ok = checks.reject { |name, _| name == 'mission' }.values.all?(true)
aggregate_exit = if interrupted then interrupted == 'INT' ? 130 : 143
                 elsif mission_ok && capture_ok && reason.nil? then 0
                 elsif !mission_ok && !capture_ok then 12
                 elsif !mission_ok then 10
                 else 11
                 end
files = Dir.glob(File.join(run, '**/*')).select { |path| File.file?(path) }
write_new(File.join(run, 'aggregate.json'), {
  capture_plan_id: 'full-default74-depth10-evidence-v16', collection_independent_of_E7_success: true,
  E7_coverage_status: 'FAILED_OR_PENDING_RETAINED_NO_PASS', independent_fresh_context: frozen_independent_context,
  source_identity: identity, mode: 'full', scenario_id: scenario_id, scenario_catalog_version: 2,
  scenario_truth_passed_to_production: false, completed_smoke_runs: smoke_reviews, mission_return_code: mission_rc,
  installed_goal_checker_artifacts: frozen_goal_checker,
  localization_description_artifacts: frozen_localization_description, loaded_goal_checker_mapping_verified_by_driver: false,
  mission_status: mission && mission['status'], mission_reason: mission && mission['reason'],
  driver_interrupted: interrupted, driver_reason: reason, aggregate_return_code: aggregate_exit,
  checks: checks, verification_errors: errors,
  recorders: reports, representative_cohort_scope: 'Initial 1800 wall seconds only; not whole-mission source/B3 acceptance',
  cancelled_cohort_remains_nonpassing: true, history_closure: history_closure_receipt,
  history_closure_scope: 'Completed/unknown mission waits actual1800wall plus bounded finalization; closed same-CID failed/cancelled mission intentionally TERM partial early; explicit interruption/partial remains nonpassing; no missing-count rewrite',
  source_images_scope: 'Positive arrays only; not all processed images or a reliability sample',
  post_terminal_observer_errors: post_terminal_observer_errors,
  actual_post_terminal_restoration_and_stopped_observers_required: true,
  bag_scope: 'Fourteen topics including raw RGB/depth/calibration; file-zstd canonical chunks need closed offline decompression before SQLite readers; counts/global interval are not delivery continuity proof',
  mission_person_scoring_verified: false, E7_pass_claimed: false, final_acceptance_pass_claimed: false,
  frozen_artifacts: files.map { |path| artifact(path) }
})
File.write(File.join(run, 'driver.exit'), "#{aggregate_exit}\n")
puts JSON.generate({run: run, scenario_id: scenario_id, mission_rc: mission_rc, aggregate_rc: aggregate_exit, checks: checks})
exit aggregate_exit
