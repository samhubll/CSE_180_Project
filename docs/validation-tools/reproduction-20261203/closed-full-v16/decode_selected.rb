# Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
# CLOSED SQLite only. Preserves all real captured arrays, no invented boxes.
require_relative 'closed_guards'
require '/MRTP/CSE180/src/CSE_180_Project/docs/validation-tools/offline-bag-cdr'
abort 'Usage decode_selected.rb CLOSED_RUN CLOSED_CONVERSION NEW_OUTPUT' unless ARGV.size==3
run,conversion,out=ARGV.map{|p|File.expand_path(p)};hold,variant,stop=e7_closed!(run)
raise 'Output exists' if File.exist?(out)
raise 'Conversion unfinished/failed' unless File.read(conversion+'/convert.exit').strip=='0'
proof=JSON.parse(File.read(conversion+'/input-manifest.json'))
proof.fetch('canonical').each{|p|raise 'Canonical changed since conversion' unless e7_pin(p.fetch('path'))[:sha256]==p.fetch('sha256')}
proof.fetch('copied_parts').each{|p|raise 'Compressed copy changed' unless e7_pin(p.fetch('path'))[:sha256]==p.fetch('sha256')}
meta=YAML.safe_load(File.read(conversion+'/uncompressed/metadata.yaml')).fetch('rosbag2_bagfile_information')
raise 'Output is still compressed' unless meta['compression_mode'].to_s.empty?&&meta['compression_format'].to_s.empty?
parts=meta.fetch('relative_file_paths').map{|p|raise 'Unsafe uncompressed path' unless File.basename(p)==p&&p.end_with?('.db3');conversion+'/uncompressed/'+p}
camera=JSON.parse(File.read(run+'/camera/manifest.json'));raise 'Wrong camera context/version' unless camera['source_context_identity']==variant&&camera['recorder_protocol_version']==5
frames=File.readlines(run+'/camera/frames.jsonl').map{|l|JSON.parse(l)};by=frames.to_h{|f|[f.fetch('source_ns'),f]};raise 'Duplicate captured source' unless by.size==frames.size
credited={};hold.fetch('views').each{|v|v.fetch('image_poses').each{|p|s=p.fetch('source_ns');raise 'Repeated credited source' if credited[s];credited[s]=p.merge('waypoint'=>v['waypoint'],'heading'=>v['heading'])}}
needed=(credited.keys+frames.reject{|f|f.fetch('boxes').empty?}.map{|f|f['source_ns']}).uniq.sort;wanted=(needed+by.keys).uniq.to_h{|t|[t,true]}
FileUtils.mkdir_p(out+'/depth');FileUtils.mkdir_p(out+'/rgb');raw_rgb={};raw_arrays={};depth={};cal=[];tf=[];static=[];odom=[];amcl=[];commands=[];markers=[];partproof=[]
require_relative 'camera_cdr'

parts.each do |path|
 raise 'Not SQLite' unless File.binread(path,16)=="SQLite format 3\0"
 db=Database.new(path);integrity=[];db.each('PRAGMA integrity_check'){|s|integrity<<text_col(s,0)};raise 'SQLite corrupt' unless integrity==['ok']
 names={};db.each('SELECT id,name FROM topics'){|s|names[Sqlite.sqlite3_column_int64(s,0)]=text_col(s,1)}
 ids=names.select{|_,v|%w[/rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info /people/detections /tf /tf_static /odom /amcl_pose /cmd_vel /people/markers].include?(v)}.keys
 db.each("SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (#{ids.join(',')}) ORDER BY timestamp,id") do |s|
  name=names.fetch(Sqlite.sqlite3_column_int64(s,0));receipt=Sqlite.sqlite3_column_int64(s,1);c=Cdr.new(blob_col(s,2))
  case name
  when '/rgbd_camera/image'
   im=c.image;next unless wanted.key?(im[:source_ns]);raise 'Conflicting raw RGB' if raw_rgb[im[:source_ns]]&&raw_rgb[im[:source_ns]][:payload_sha256]!=Digest::SHA256.hexdigest(im[:payload])
   if credited.key?(im[:source_ns]) && !by.key?(im[:source_ns])
    raise 'Raw credited RGB layout unsupported' unless im[:encoding]=='rgb8'&&im[:step]==im[:width]*3&&im[:payload].bytesize==im[:width]*im[:height]*3
    File.binwrite(out+"/rgb/source_#{im[:source_ns]}.ppm","P6\n#{im[:width]} #{im[:height]}\n255\n"+im[:payload])
   end
   raw_rgb[im[:source_ns]]=im.reject{|k,_|k==:payload}.merge(payload_sha256:Digest::SHA256.hexdigest(im[:payload]),receipt_ns:receipt)
  when '/rgbd_camera/depth_image'
   im=c.image;next unless needed.bsearch{|t|t>=im[:source_ns]-20_000_000}&.then{|t|(t-im[:source_ns]).abs<=20_000_000}
   file=out+"/depth/source_#{im[:source_ns]}.bin";digest=Digest::SHA256.hexdigest(im[:payload])
   raise 'Conflicting same-source depth' if depth[im[:source_ns]]&&depth[im[:source_ns]][:payload_sha256]!=digest
   File.binwrite(file,im[:payload]);depth[im[:source_ns]]=im.reject{|k,_|k==:payload}.merge(file:file,payload_sha256:digest,receipt_ns:receipt)
  when '/rgbd_camera/camera_info';cal<<c.camera.merge(receipt_ns:receipt)
  when '/people/detections'
   ar=c.array;raise 'Conflicting duplicate array' if raw_arrays[ar[:source_ns]]&&raw_arrays[ar[:source_ns]].reject{|k,_|k==:receipt_ns}!=ar
   raw_arrays[ar[:source_ns]]=ar.merge(receipt_ns:receipt)
  when '/people/markers';markers<<{receipt_ns:receipt,markers:c.markers}
  when '/odom';odom<<c.full_odometry.merge(receipt_ns:receipt)
  when '/amcl_pose';amcl<<c.amcl_pose.merge(receipt_ns:receipt)
  when '/cmd_vel';commands<<{receipt_ns:receipt,linear_velocity_xyz:3.times.map{c.double},angular_velocity_xyz:3.times.map{c.double}}
  when '/tf','/tf_static'
   c.u32.times do
    t=c.transform.merge(receipt_ns:receipt);(name=='/tf' ? tf:static)<<t
   end
  end
 end
 db.close;partproof<<e7_pin(path)
end
original_saved_camera_sources=by.keys.sort
# Raw reconstructed credited RGB/NN arrays are marked DERIVATIVE, never CameraV5 captures.
credited.keys.sort.each do |t|
 next if by.key?(t)
 rgb=raw_rgb[t];ar=raw_arrays[t];image=out+"/rgb/source_#{t}.ppm"
 next unless rgb&&ar&&File.file?(image)&&rgb[:frame]==ar[:frame]&&rgb[:source_ns]==ar[:source_ns]
 bytes=File.binread(image)
 f={'source_ns'=>t,'array_source_ns'=>t,'source_context_identity'=>variant,'frame'=>rgb[:frame],'array_frame'=>ar[:frame],'exact_header_match'=>true,'empty_detection_array'=>ar[:boxes].empty?,'boxes'=>JSON.parse(JSON.generate(ar[:boxes].map{|b|b.reject{|k,_|k.to_s=='id'}})),'file'=>image,'width'=>rgb[:width],'height'=>rgb[:height],'ppm_bytes'=>bytes.bytesize,'ppm_sha256'=>Digest::SHA256.hexdigest(bytes),'arrival_latency_sim_sec'=>nil,'raw_credited_reconstruction'=>true,'saved_by_CameraV5'=>false}
 frames<<f;by[t]=f
end
frames.each do |f|
 f['saved_by_CameraV5']=true unless f.key?('saved_by_CameraV5')
 raise 'Bad captured source header' unless f['source_ns']>0&&f['source_ns']==f['array_source_ns']&&f['frame']==f['array_frame']&&f['exact_header_match']&&f['source_context_identity']==variant
 image_path=f.fetch('file');image_path=run+'/camera/'+image_path unless image_path.start_with?('/');bytes=File.binread(image_path);raise 'PPM hash/size changed' unless bytes.bytesize==f['ppm_bytes']&&Digest::SHA256.hexdigest(bytes)==f['ppm_sha256']
 header="P6\n#{f['width']} #{f['height']}\n255\n";raise 'Malformed PPM' unless bytes.start_with?(header)&&bytes.bytesize==header.bytesize+f['width']*f['height']*3
 rgb=raw_rgb[f['source_ns']];f['raw_rgb_join']=rgb ? (rgb[:frame]==f['frame']&&rgb[:encoding]=='rgb8'&&rgb[:width]==f['width']&&rgb[:height]==f['height']&&rgb[:step]==f['width']*3&&rgb[:payload_sha256]==Digest::SHA256.hexdigest(bytes.byteslice(header.bytesize..))) : false
 ar=raw_arrays[f['source_ns']]
 clean=lambda{|b|b.reject{|k,_|k.to_s=='id'}.transform_keys(&:to_s).transform_values{|v|v.is_a?(Array) ? v.map{|h|h.transform_keys(&:to_s)}:v}}
 f['raw_array_join']=ar ? ar[:frame]==f['array_frame']&&ar[:boxes].map{|b|clean.call(b)}==f['boxes'] : false
 f['credited_pose']=credited[f['source_ns']]
end
credited_inputs=credited.map do |t,p|
 rgb=raw_rgb[t];ar=raw_arrays[t];depthmatch=depth.values.select{|x|(x[:source_ns]-t).abs<=20_000_000&&x[:frame]=='oakd_rgb_camera_optical_frame'}.min_by{|x|(x[:source_ns]-t).abs}
 {source_ns:t,raw_RGB:rgb,raw_array:ar,raw_depth:depthmatch,raw_source_headers_match:!!(rgb&&ar&&rgb[:source_ns]==ar[:source_ns]&&rgb[:frame]==ar[:frame]),depth_match_within20ms:!depthmatch.nil?,positive_PPM_observed:original_saved_camera_sources.include?(t),raw_credited_RGB_reconstructed:!!by[t]&.fetch('raw_credited_reconstruction',false)}
end
payload={scope:'Closed captured-source/rawRGB/real-array/depth/TF extraction; raw joins or replay never substitute for actual production decisions',source_identity:variant,parent_source_identity:variant,hold:hold,post_terminal_stop:stop,camera_manifest:camera,frames:frames,credited_raw_inputs:credited_inputs,raw_marker_snapshots:markers,raw_detection_arrays:raw_arrays.values,depth:depth.values,calibration:cal,tf:tf,static:static.uniq,odometry:odom,amcl:amcl,commanded_velocities:commands,raw_parts:partproof,canonical_manifest:proof,original_saved_camera_sources:original_saved_camera_sources,credited_sources_missing_saved_PPM:credited.keys-original_saved_camera_sources,credited_sources_without_any_RGB_reconstruction:credited.keys-by.keys,input_artifacts:[e7_pin(run+'/mission.json'),e7_pin(run+'/mission.json.mission.log'),e7_pin(run+'/camera/manifest.json'),e7_pin(run+'/camera/frames.jsonl'),e7_pin(__FILE__),e7_pin('/MRTP/CSE180/src/CSE_180_Project/docs/validation-tools/offline-bag-cdr.rb')]}
File.write(out+'/decoded.json',JSON.generate(payload)+"\n");puts JSON.generate({frames:frames.size,credited:credited.size,positive:frames.count{|f|!f['boxes'].empty?},all_raw_RGB_joins:frames.all?{|f|f['raw_rgb_join']},all_raw_array_joins:frames.all?{|f|f['raw_array_join']},depth_payloads:depth.size,E7_pass_claimed:false})
