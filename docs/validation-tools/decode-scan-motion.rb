require 'json'
require 'digest'
require_relative 'offline-bag-cdr'
abort 'Usage: decode-scan-motion.rb RUN_DIRECTORY NEW_OUTPUT_DIRECTORY START_NS END_NS' unless ARGV.size==4
run,out,start_text,end_text=ARGV
start_ns=Integer(start_text);end_ns=Integer(end_text);raise 'Invalid source interval' unless start_ns>0&&end_ns>start_ns
Dir.mkdir(out)

class Cdr
 def float;align(4);take(4).unpack1(@little ? 'e':'g');end
 def grid
  h=header;load=[i32,u32];resolution=float;width=u32;height=u32;origin=3.times.map{double};q=4.times.map{double};n=u32;raise 'Grid size differs' unless n==width*height;h.merge(load_time:load,resolution:resolution,width:width,height:height,origin_xyz:origin,origin_q:q,data:take(n).unpack('c*'))
 end
 def pose;{xyz:3.times.map{double},q:4.times.map{double}};end
 def amcl;h=header;h.merge(pose:pose,covariance:36.times.map{double});end
 def scan;h=header;v=7.times.map{float};n=u32;h.merge(angle_min:v[0],angle_max:v[1],angle_increment:v[2],time_increment:v[3],scan_time:v[4],range_min:v[5],range_max:v[6],ranges:n.times.map{float});end
 def odom_full;h=header;child=string;p=pose;cov=36.times.map{double};v=6.times.map{double};h.merge(child:child,pose:p,twist:v);end
end
def yaw(q);x,y,z,w=q;Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));end
def angle(v);Math.atan2(Math.sin(v),Math.cos(v));end
db=Database.new(run+'/raw-bag/raw-bag_0.db3')
topics={};db.each('SELECT id,name,type FROM topics'){|s|topics[Sqlite.sqlite3_column_int64(s,0)]={name:text_col(s,1),type:text_col(s,2)}}
puts JSON.generate(topics)
grid=nil;integrity=[]
db.each('PRAGMA integrity_check'){|s|integrity<<text_col(s,0)}
raise 'SQLite integrity check failed' unless integrity==['ok']
db.each("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/map') ORDER BY timestamp LIMIT 1"){|s|grid=Cdr.new(blob_col(s,0)).grid}
raise 'No recorded occupancy map' unless grid
File.write(File.join(out,'bag-grid.json'),JSON.generate(grid)+"\n")

tf=[];static=[];amcl=[];scan=[];odom=[]
db.each('SELECT timestamp,topic_id,data FROM messages ORDER BY timestamp,id') do |s|
 receipt=Sqlite.sqlite3_column_int64(s,0);topic=topics[Sqlite.sqlite3_column_int64(s,1)][:name]
 next unless %w[/tf /tf_static /amcl_pose /scan /odom].include?topic
 c=Cdr.new(blob_col(s,2))
 case topic
 when '/tf','/tf_static'
  n=c.u32;n.times do
   row=c.transform.merge(receipt_ns:receipt)
   (topic=='/tf' ? tf:static)<<row
  end
 when '/amcl_pose';amcl<<c.amcl.merge(receipt_ns:receipt)
 when '/scan';row=c.scan;row[:ranges].map!{|v|v.finite? ? v : (v.nan? ? "NaN" : (v>0 ? "+Inf" : "-Inf"))};scan<<row.merge(receipt_ns:receipt) if row[:source_ns].between?(start_ns,end_ns)
 when '/odom';row=c.odom_full;odom<<row.merge(receipt_ns:receipt) if row[:source_ns].between?(start_ns-1000000000,end_ns+1000000000)
 end
end
db.close
native=[]
File.foreach(run+'/native-poses.jsonl') do |line|
 j=JSON.parse(line);stamp=j.fetch('header').fetch('stamp');t=stamp.fetch('sec','0').to_i*1000000000+stamp.fetch('nsec',0).to_i
 next unless t.between?(start_ns-1000000000,end_ns+1000000000)
 p=j.fetch('pose').find{|p|p['name']=='turtlebot4'};next unless p
 native<<{source_ns:t,xyz:%w[x y z].map{|k|p.fetch('position',{}).fetch(k,0)},q:%w[x y z w].map{|k|p.fetch('orientation',{}).fetch(k,0)}}
end
decoded={run:run,reader_source_sha256:Digest::SHA256.file(__FILE__).hexdigest,topics:topics,sqlite_integrity_check:integrity,static:static.uniq,tf:tf.select{|r|r[:source_ns].between?(start_ns-1000000000,end_ns+1000000000)},amcl:amcl,scans:scan,odometry:odom,native:native}
File.write(File.join(out,'bag-decoded.json'),JSON.pretty_generate(decoded)+"\n")
puts JSON.pretty_generate({static:static.uniq,tf_edges:tf.group_by{|r|[r[:frame],r[:child]]}.transform_values(&:size),amcl:amcl.select{|r|r[:source_ns].between?(start_ns,end_ns)},scan_count:scan.size,native_count:native.size})
