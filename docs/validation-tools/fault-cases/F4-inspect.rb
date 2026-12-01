#!/usr/bin/env ruby
# Offline-only inspection of real saved C++ collector JSON, search logs and
# SQLite rosbag CDR bytes. No ROS/Gazebo API or message publication.
require 'json'; require 'yaml'; require 'digest'; require 'fiddle/import'; require 'time'
module Sqlite
 extend Fiddle::Importer
 dlload 'libsqlite3.so.0'
 extern 'int sqlite3_open_v2(const char*, void*, int, const char*)'
 extern 'int sqlite3_close(void*)'
 extern 'int sqlite3_prepare_v2(void*, const char*, int, void*, void*)'
 extern 'int sqlite3_step(void*)'
 extern 'int sqlite3_finalize(void*)'
 extern 'long long sqlite3_column_int64(void*, int)'
 extern 'void* sqlite3_column_text(void*, int)'
 extern 'void* sqlite3_column_blob(void*, int)'
 extern 'int sqlite3_column_bytes(void*, int)'
end
def pointer_slot; Fiddle::Pointer.malloc(Fiddle::SIZEOF_VOIDP).tap{|p|p[0,Fiddle::SIZEOF_VOIDP]=[0].pack('J')};end
def load_pointer(slot);Fiddle::Pointer.new(slot[0,Fiddle::SIZEOF_VOIDP].unpack1('J'));end
class Database
 def initialize(path)
  out=pointer_slot;raise 'Could not open readonly bag database' unless Sqlite.sqlite3_open_v2(path,out,1,nil)==0;@db=load_pointer(out)
 end
 def each(sql)
  out=pointer_slot;raise 'SQLite prepare failed' unless Sqlite.sqlite3_prepare_v2(@db,sql,-1,out,nil)==0;statement=load_pointer(out)
  begin
   loop do
    rc=Sqlite.sqlite3_step(statement);break if rc==101;raise "SQLite step failed #{rc}" unless rc==100;yield statement
   end
  ensure;Sqlite.sqlite3_finalize(statement);end
 end
 def close;Sqlite.sqlite3_close(@db);end
end
def text_col(s,i);p=Sqlite.sqlite3_column_text(s,i);p.to_i.zero? ? '' : p.to_s;end
def blob_col(s,i);n=Sqlite.sqlite3_column_bytes(s,i);p=Sqlite.sqlite3_column_blob(s,i);p.to_s(n);end
class Cdr
 def initialize(bytes)
  raise 'Unsupported CDR encapsulation' unless bytes.bytesize>=4&&bytes.getbyte(0)==0&&[0,1].include?(bytes.getbyte(1));@bytes=bytes;@little=bytes.getbyte(1)==1;@at=4
 end
 def align(n);@at+=(-( @at-4))%n;end
 def take(n);v=@bytes.byteslice(@at,n);raise 'Truncated CDR' unless v&&v.bytesize==n;@at+=n;v;end
 def u32;align(4);take(4).unpack1(@little ? 'L<' : 'L>');end
 def i32;align(4);take(4).unpack1(@little ? 'l<' : 'l>');end
 def double;align(8);take(8).unpack1(@little ? 'E' : 'G');end
 def string;n=u32;raise 'Bad CDR string size' unless n.between?(1,1048576);s=take(n);raise 'Unterminated CDR string' unless s.getbyte(n-1)==0;s.byteslice(0,n-1);end
 def header
  sec=i32;ns=u32;raise 'Malformed source stamp' unless ns<1000000000;{source_ns:sec*1000000000+ns,frame:string}
 end
 def transform
  h=header;h[:child]=string;h[:translation]=3.times.map{double};h[:quaternion]=4.times.map{double};raise 'Nonfinite TF' unless (h[:translation]+h[:quaternion]).all?(&:finite?);raise 'Nonunit TF quaternion' unless (h[:quaternion].sum{|q|q*q}-1).abs<=0.001;h
 end
 def odometry
  h=header;h[:child]=string;7.times{double};36.times{double};v=6.times.map{double};36.times{double};raise 'Nonfinite odometry' unless v.all?(&:finite?);h[:linear_speed]=Math.hypot(v[0],v[1]);h[:angular_speed]=v[5].abs;h
 end
end
def json(path);JSON.parse(File.read(path));end
def save_new(path,row);File.open(path,File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(row)};end
def positive_matched_rejection(r)
 r.fetch('boxes',0)>0&&r['frame']=='oakd_rgb_camera_optical_frame'&&r.dig('history_at_decision','nearest_rgb','delta_ns')==0&&r.dig('history_at_decision','nearest_depth','delta_ns').is_a?(Numeric)&&r.dig('history_at_decision','nearest_depth','delta_ns').abs<=20000000&&r.dig('image_time_tf_at_decision','available')==false
end
def exact_latest_buffer_witness(r)
 latest=r['latest_time_tf_at_decision'];return false unless latest.is_a?(Hash)
 common=latest['latest_common_source_ns'];started=latest['lookup_started_ns'];completed=latest['lookup_completed_ns'];decision=r['decision_ns'];source=r['source_ns']
 latest['attempted']==true&&latest['diagnostic_only']==true&&latest['used_for_localization']==false&&
  latest['same_buffer_as_image_time_lookup']==true&&latest['target_frame']=='map'&&
  latest['source_frame']=='oakd_rgb_camera_optical_frame'&&latest['available']==true&&latest['finite']==true&&
  [common,started,completed,decision,source].all?{|v|v.is_a?(Integer)&&v>0}&&
  common>source&&started<=completed&&completed<=decision
end
mode=ARGV.shift
case mode
when 'self-test-latest-buffer'
 latest={'attempted'=>true,'diagnostic_only'=>true,'used_for_localization'=>false,
  'same_buffer_as_image_time_lookup'=>true,'target_frame'=>'map',
  'source_frame'=>'oakd_rgb_camera_optical_frame','available'=>true,'finite'=>true,
  'latest_common_source_ns'=>200,'lookup_started_ns'=>250,'lookup_completed_ns'=>251}
 row={'source_ns'=>100,'decision_ns'=>252,'latest_time_tf_at_decision'=>latest}
 cases=[['complete diagnostic witness',row,true],['old capture missing field',row.reject{|k,_|k=='latest_time_tf_at_decision'},false]]
 {'available'=>false,'finite'=>false,'same_buffer_as_image_time_lookup'=>false,
  'used_for_localization'=>true,'latest_common_source_ns'=>100,'target_frame'=>'odom',
  'lookup_completed_ns'=>253}.each do |key,value|
  cases<<["reject #{key}",row.merge('latest_time_tf_at_decision'=>latest.merge(key=>value)),false]
 end
 cases.each{|name,value,expected|raise "Diagnostic predicate failed: #{name}" unless exact_latest_buffer_witness(value)==expected}
 puts JSON.generate({kind:'offline_predicate_self_test_only',checks:cases.size,passed:true,live_cases:'UNRUN',acceptance_PASS_claimed:false})
when 'prephase'
 path,out=ARGV;a=json(path);rows=a.fetch('rejection_records',[]).select{|r|positive_matched_rejection(r)}
 checks={partial_nonpassing:a['interrupted']==true&&a['collection_completed']==false&&a['pass']==false,actual_positive_matched_sources:rows.map{|r|r['source_ns']}.uniq.size>=2,dynamic_map_odom_missing:a.dig('tf_chain','map_from_odom','available')==false,dynamic_odom_base_missing:a.dig('tf_chain','odom_from_base_link','available')==false,normal_static_optical_mount_available:a.dig('tf_chain','base_link_from_oakd_rgb_camera_optical_frame','available')==true}
 save_new(out,{kind:'actual_pre_relay_observations',checks:checks,positive_matched_rejections:rows,latest_positive_source_ns:rows.map{|r|r['source_ns']}.max,raw_path:path,raw_sha256:Digest::SHA256.file(path).hexdigest,acceptance_PASS_claimed:false});exit(checks.values.all? ? 0:1)
when 'wait-performance'
 log,offset,n,output=ARGV;start=Time.now;limit=Process.clock_gettime(Process::CLOCK_MONOTONIC)+30
 loop do
  rows=File.binread(log).byteslice(Integer(offset)..).to_s.lines.filter_map{|l|next unless l.include?('PERFORMANCE ');begin;j=JSON.parse(l.split('PERFORMANCE ',2)[1]);j if j['detection_count'].to_i>0&&j['confidence_threshold']==0.5;rescue JSON::ParserError;nil;end}
  if rows.map{|r|r['source_ns']}.uniq.size>=Integer(n);save_new(output,{observed:true,utc:Time.now.utc.iso8601(6),distinct_positive_sources:rows.map{|r|r['source_ns']}.uniq,performance_rows:rows});exit 0;end
  if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=limit;save_new(output,{observed:false,reason:'no_sufficient_actual_positive_performance',positive_rows:rows});exit 1;end
  sleep 0.05
 end
when 'wait-search-confirmation'
 log,floor,out=ARGV;limit=Process.clock_gettime(Process::CLOCK_MONOTONIC)+45
 loop do
  rows=File.readlines(log).filter_map do |l|
   m=/Observation source=(\d+)\.(\d{9}).* map=\(([-+\d.eE]+),([-+\d.eE]+),([-+\d.eE]+)\) id=(\d+) images=(\d+) confirmed=(yes|no)/.match(l);next unless m
   row={source_ns:m[1].to_i*1000000000+m[2].to_i,xyz:m[3..5].map(&:to_f),id:m[6].to_i,observations:m[7].to_i,confirmed:m[8]=='yes'};row if row[:source_ns]>Integer(floor)&&row[:xyz].all?(&:finite?)
  end
  valid=rows.group_by{|r|r[:id]}.values.any?{|g|g.map{|r|r[:source_ns]}.uniq.size>=2&&g.any?{|r|r[:confirmed]&&r[:observations]>=2}}
  if valid;save_new(out,{observed:true,rows:rows,scope:'Actual new positive localizations; raw TF-domain inspection still required.'});exit 0;end
  if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=limit;save_new(out,{observed:false,reason:'no_actual_later_finite_confirmation',rows:rows});exit 1;end
  sleep 0.05
 end
when 'bag'
 dir=ARGV.fetch(0);pre=json(File.join(dir,'prephase-proof.json'));history=json(File.join(dir,'history.json'));tf=[];static=[];input_hashes={};out_hashes=[];detections={};rgbs={};depths=[];odometry=[];topics=[]
 databases=Dir.glob(File.join(dir,'raw-bag','*.db3')).sort;abort 'No actual SQLite bag' if databases.empty?
 databases.each do |path|
  db=Database.new(path);topic_map={}
  db.each('SELECT id,name,type,serialization_format,offered_qos_profiles FROM topics') do |s|
   row={id:Sqlite.sqlite3_column_int64(s,0),name:text_col(s,1),type:text_col(s,2),serialization:text_col(s,3),offered_qos:text_col(s,4)};topic_map[row[:id]]=row;topics<<row.merge(database:path)
  end
  wanted=%w[/tf /validation/late_tf /tf_static /people/detections /rgbd_camera/image /rgbd_camera/depth_image /odom]
  ids=topic_map.values.select{|r|wanted.include?(r[:name])}.map{|r|r[:id]};raise 'Empty relevant bag topics' if ids.empty?
  db.each("SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (#{ids.join(',')}) ORDER BY timestamp,id") do |s|
   topic_row=topic_map.fetch(Sqlite.sqlite3_column_int64(s,0));raise 'Unexpected serialized format' unless topic_row[:serialization]=='cdr';topic=topic_row[:name];receipt=Sqlite.sqlite3_column_int64(s,1);bytes=blob_col(s,2);cdr=Cdr.new(bytes)
   case topic
   when '/tf','/validation/late_tf','/tf_static'
    hash=Digest::SHA256.hexdigest(bytes);input_hashes[hash]=true if topic=='/tf';out_hashes<<hash if topic=='/validation/late_tf';count=cdr.u32;raise 'Excessive TF batch' if count>2048
    count.times do
     row=cdr.transform.merge(bag_ns:receipt)
     static<<row if topic=='/tf_static';tf<<row if topic=='/validation/late_tf'
    end
   when '/people/detections';h=cdr.header;count=cdr.u32;raise 'Malformed detection count' if count>10000;detections[h[:source_ns]]=h.merge(boxes:count,bag_ns:receipt)
   when '/rgbd_camera/image';h=cdr.header;rgbs[h[:source_ns]]=h
   when '/rgbd_camera/depth_image';depths<<cdr.header
   when '/odom';odometry<<cdr.odometry.merge(bag_ns:receipt)
   end
  end
  db.close
 end
 edges=[['map','odom'],['odom','base_link']]
 edge_rows=edges.to_h{|edge|[edge,tf.select{|r|[r[:frame],r[:child]]==edge}]}
 domain_at=->(time){ranges=edges.map{|edge|rows=edge_rows[edge].select{|r|r[:bag_ns]<=time};rows.empty? ? nil : rows.map{|r|r[:source_ns]}.minmax};next nil if ranges.any?(&:nil?);lo=ranges.map(&:first).max;hi=ranges.map(&:last).min;lo<=hi ? {earliest_common_source_ns:lo,latest_common_source_ns:hi}:nil}
 global_lower=edges.map{|edge|edge_rows[edge].map{|r|r[:source_ns]}.min};global_lower=global_lower.all? ? global_lower.max : nil
 matches_raw=->(source){d=detections[source];d&&d[:boxes]>0&&d[:frame]=='oakd_rgb_camera_optical_frame'&&rgbs[source]&&depths.any?{|r|r[:frame]=='oakd_rgb_camera_optical_frame'&&(r[:source_ns]-source).abs<=20000000}}
 accepted=[];rejected={}
 File.foreach(File.join(dir,'search.log')) do |l|
  if (m=/Observation source=(\d+)\.(\d{9}).* map=\(([-+\d.eE]+),([-+\d.eE]+),([-+\d.eE]+)\) id=(\d+) images=(\d+) confirmed=(yes|no)/.match(l));accepted<<{source_ns:m[1].to_i*1000000000+m[2].to_i,xyz:m[3..5].map(&:to_f),id:m[6].to_i,observations:m[7].to_i,confirmed:m[8]=='yes'}
  elsif (m=/Localization rejection source=(\d+)\.(\d{9}) reason=(.*)$/.match(l));(rejected[m[1].to_i*1000000000+m[2].to_i]||=[])<<m[3].strip
  end
 end
 strong=history.fetch('rejection_records',[]).filter_map do |r|
  next unless positive_matched_rejection(r)&&r.dig('image_time_tf_at_decision','reason').to_s.match?(/extrapolat|earliest data/i)&&matches_raw.call(r['source_ns'])
  next unless exact_latest_buffer_witness(r)
  d=domain_at.call(r.fetch('decision_ns'));next unless d&&r.fetch('source_ns')<d[:earliest_common_source_ns]&&r.fetch('decision_ns')-r.fetch('source_ns')<=5000000000
  {source_ns:r['source_ns'],decision_ns:r['decision_ns'],actual_latest_chain_domain:d,same_buffer_latest_time_tf_at_decision:r.fetch('latest_time_tf_at_decision'),historical_error:r.dig('image_time_tf_at_decision','reason'),actual_search_rejections:rejected.fetch(r['source_ns'],[])}
 end
 old=global_lower ? detections.values.select{|r|r[:boxes]>0&&r[:source_ns]<global_lower}.map{|r|r[:source_ns]}:[]
 processed=history.fetch('processed_records',[]).to_h{|r|[r.fetch('source_ns'),r]}
 fresh=accepted.select{|r|global_lower&&r[:source_ns]>=global_lower&&matches_raw.call(r[:source_ns])&&processed[r[:source_ns]]&&r[:xyz].all?(&:finite?)}
 qos_rows=topics.select{|r|r[:name]=='/validation/late_tf'};qos_ok=!qos_rows.empty?&&qos_rows.all? do |r|
  profiles=YAML.safe_load(r[:offered_qos],permitted_classes:[],aliases:false);profiles.is_a?(Array)&&!profiles.empty?&&profiles.all?{|q|[1,'reliable'].include?(q['reliability'])&&[2,'volatile'].include?(q['durability'])}
 end
 static_graph=Hash.new{|h,k|h[k]=[]};static.each{|r|static_graph[r[:frame]]<<r[:child];static_graph[r[:child]]<<r[:frame]};seen=['base_link'];seen.each{|f|static_graph[f].each{|c|seen<<c unless seen.include?(c)}}
 same_buffer_witness_observed=strong.any?{|r|r[:actual_search_rejections].include?('unavailable_image_time_tf')}
 checks={positive_historical_rejection_with_same_buffer_latest_tf:same_buffer_witness_observed,actual_prephase_proof:pre.fetch('checks').values.all?,actual_volatile_reliable_relay_publisher:qos_ok,normal_static_optical_chain:seen.include?('oakd_rgb_camera_optical_frame'),actual_dynamic_edges:edges.all?{|edge|!edge_rows[edge].empty?},relay_serialized_output_unchanged:out_hashes.size>=2&&out_hashes.all?{|h|input_hashes[h]},positive_historical_rejection_with_published_latest_chain_domain:strong.any?{|r|r[:actual_search_rejections].include?('unavailable_image_time_tf')},no_old_positive_source_accepted:!old.empty?&&accepted.none?{|r|old.include?(r[:source_ns])},later_actual_finite_confirmation:fresh.group_by{|r|r[:id]}.values.any?{|g|g.map{|r|r[:source_ns]}.uniq.size>=2&&g.any?{|r|r[:confirmed]&&r[:observations]>=2}},stationary_recorded_odometry:odometry.size>=3&&odometry.all?{|r|r[:source_ns]>0&&r[:frame]=='odom'&&%w[base_link base_footprint].include?(r[:child])&&r[:linear_speed]<=0.02&&r[:angular_speed]<=0.03},partial_history_not_relabelled_pass:history['interrupted']==true&&history['collection_completed']==false&&history['pass']==false}
 result={schema_version:1,kind:'historical_tf_candidate_evidence_review',checks:checks,status:checks.values.all? ? 'READY_FOR_ROOT_REVIEW':'INCOMPLETE_OR_CONTRADICTED',acceptance_PASS_claimed:false,global_earliest_common_source_ns:global_lower,old_positive_sources:old,strong_historical_rejections:strong,actual_fresh_observations:fresh,receiver_buffer_latest_at_exact_rejection_directly_measured:same_buffer_witness_observed,latest_drop_diagnostic_records:history.fetch('rejection_records',[]).count{|r|r.key?('latest_time_tf_at_decision')},receiver_buffer_latest_chain_at_finalization:history.fetch('tf_chain',{}),actual_relay_qos:qos_rows,relayed_transform_counts:edge_rows.to_h{|edge,rows|[edge.join('->'),rows.size]},relay_output_serialized_messages:out_hashes.size,unmatched_output_hashes:out_hashes.count{|h|!input_hashes[h]},recorded_odometry_samples:odometry.size,raw_bag_hashes:Dir.glob(File.join(dir,'raw-bag','*')).select{|p|File.file?(p)}.map{|p|{path:p,sha256:Digest::SHA256.file(p).hexdigest}},limitations:['This readonly offline reader does not execute ROS or manufacture headers.','The fixed map->odom->base_link dynamic-edge expectation must match the actual configured course chain.','A finite actual latest lookup from the same receiver buffer during the drop decision is required; old captures without latest_time_tf_at_decision remain unverified.','The historical and latest lookups are sequential within one decision, not an atomic TF transaction.','Raw bag receipt before the C++ rejection decision is also required for the independent published-chain-domain witness; missing messages never certify this.','No person truth/accuracy or complete mission acceptance follows.','The intentionally interrupted C++ source-history results remain incomplete/nonpassing.']}
 save_new(File.join(dir,'historical-assessment.json'),result);exit(checks.values.all? ? 0:1)
else;abort "Unknown F4 inspection mode #{mode}"
end
