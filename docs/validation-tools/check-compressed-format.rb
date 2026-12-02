#!/usr/bin/env ruby
# Offline validation only. Both input and conversion must be finalized.
require_relative 'offline-bag-cdr'
abort 'Usage: check-compressed-format.rb CLOSED_FORMAT_ROOT OUTPUT_JSON' unless ARGV.size == 2
root, output = ARGV
abort 'Output exists' if File.exist?(output)
%w[driver.exit recorder.exit pid-dead.exit conversion/convert.exit].each do |name|
  abort "Unsuccessful or unfinished capture: #{name}" unless File.read(root + '/' + name).strip == '0'
end
process = JSON.parse(File.read(root + '/recorder-process.json'))
stat = '/proc/' + process.fetch('pid').to_s + '/stat'
if File.file?(stat)
  abort 'Recorder still alive' if File.read(stat).split(') ', 2).last.split[19] == process.fetch('start_ticks')
end
canonical = YAML.load_file(root + '/raw-bag/metadata.yaml').fetch('rosbag2_bagfile_information')
converted = YAML.load_file(root + '/conversion/uncompressed/metadata.yaml').fetch('rosbag2_bagfile_information')
abort 'Wrong compressed format' unless canonical['compression_mode'] == 'FILE' && canonical['compression_format'] == 'zstd'
abort 'Conversion still compressed' unless converted['compression_mode'].to_s.empty? && converted['compression_format'].to_s.empty?
compressed = canonical.fetch('relative_file_paths').map do |name|
  abort 'Not a compressed SQLite part' unless name.end_with?('.db3.zstd')
  path = root + '/raw-bag/' + name
  copy = root + '/conversion/input-copy/' + name
  digest = Digest::SHA256.file(path).hexdigest
  abort 'Canonical compressed bytes differ from conversion input copy' unless digest == Digest::SHA256.file(copy).hexdigest
  {path: path, bytes: File.size(path), sha256: digest}
end
def inspect_database(path)
  abort 'Not SQLite' unless File.binread(path, 16) == "SQLite format 3\0"
  db = Database.new(path)
  integrity = []
  db.each('PRAGMA integrity_check') { |s| integrity << text_col(s, 0) }
  abort 'SQLite integrity failed' unless integrity == ['ok']
  names = {}
  db.each('SELECT id,name,type FROM topics') { |s| names[Sqlite.sqlite3_column_int64(s, 0)] = [text_col(s, 1), text_col(s, 2)] }
  rows = Hash.new { |h, k| h[k] = [] }
  camera = Hash.new { |h, k| h[k] = [] }
  db.each('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id') do |s|
    name, type = names.fetch(Sqlite.sqlite3_column_int64(s, 0))
    stamp = Sqlite.sqlite3_column_int64(s, 1)
    data = blob_col(s, 2)
    rows[name] << [stamp, Digest::SHA256.hexdigest(data)]
    next unless name.start_with?('/rgbd_camera/')
    cdr = Cdr.new(data)
    header = cdr.header
    height, width = cdr.u32, cdr.u32
    abort 'Wrong source camera dimensions/frame/time' unless height == 240 && width == 320 && header[:frame] == 'oakd_rgb_camera_optical_frame' && header[:source_ns] > 0
    if type == 'sensor_msgs/msg/Image'
      encoding, endian, step = cdr.string, cdr.take(1).unpack1('C'), cdr.u32
      size = cdr.u32
      payload = cdr.take(size)
      expected = name.end_with?('/depth_image') ? ['32FC1', 1280] : ['rgb8', 960]
      abort 'Wrong source image encoding/step/size/endian' unless [encoding, step] == expected && size == height * step && endian == 0
      camera[name] << header.merge(encoding: encoding, step: step, payload_bytes: payload.bytesize)
    else
      model = cdr.string
      distortion = Array.new(cdr.u32) { cdr.double }
      intrinsic = Array.new(9) { cdr.double }
      abort 'Nonfinite calibration' unless (distortion + intrinsic).all?(&:finite?) && intrinsic[0] > 0 && intrinsic[4] > 0
      camera[name] << header.merge(model: model, k: intrinsic)
    end
  end
  db.close
  summary = rows.transform_values do |messages|
    sorted = messages.sort
    {count: sorted.size, first_receipt_ns: sorted.first[0], last_receipt_ns: sorted.last[0], payload_sequence_sha256: Digest::SHA256.hexdigest(JSON.generate(sorted))}
  end
  [summary, camera]
end
inputs = Dir.glob(root + '/conversion/input-copy/*.db3')
outputs = Dir.glob(root + '/conversion/uncompressed/*.db3')
abort 'Expected one input/output SQLite part in bounded format check' unless inputs.size == 1 && outputs.size == 1
before, source_camera = inspect_database(inputs.first)
after, camera = inspect_database(outputs.first)
abort 'Topic counts, receipts or serialized payloads changed during conversion' unless before == after && source_camera == camera
required = %w[/rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info]
abort 'Missing source camera samples' unless required.all? { |topic| camera[topic].size > 0 }
sets = required.map { |topic| camera[topic].map { |r| r.fetch(:source_ns) }.uniq }
shared = sets.reduce(:&)
abort 'No exact RGB/depth/calibration source join' if shared.empty?
result = {scope: 'Actual stationary compressed-format and offline serialized-payload preservation check; no mission/reliability/continuity claim',
  pass: true, compressed_artifacts: compressed, canonical_metadata_compression_mode: canonical['compression_mode'],
  conversion_preserves_all_recorded_messages_and_bytes: true, topics: after,
  absent_requested_topics: %w[/search/mission_status /people/markers].reject { |name| after.key?(name) },
  zero_message_topics: canonical['topics_with_message_count'].select { |row| row['message_count'] == 0 }.map { |row| row['topic_metadata']['name'] },
  source_camera: camera.transform_values { |rows| {count: rows.size, distinct_stamps: rows.map { |r| r[:source_ns] }.uniq.size, first: rows.first, last: rows.last} },
  exact_three_stream_source_matches: shared.size, full_fourteen_topic_mission_verified: false,
  sustained_compression_queue_pressure_or_split_verified: false}
File.write(output, JSON.pretty_generate(result) + "\n")
puts JSON.generate(result.slice(:pass, :exact_three_stream_source_matches, :full_fourteen_topic_mission_verified))
