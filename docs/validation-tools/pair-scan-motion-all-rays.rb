require 'json'
require 'digest'
abort 'Usage: pair-scan-motion.rb DECODED_DIRECTORY' unless ARGV.size==1
out=ARGV[0]
def yaw(q);x,y,z,w=q;Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));end
def wrap(v);Math.atan2(Math.sin(v),Math.cos(v));end
def qmul(a,b)
 ax,ay,az,aw=a;bx,by,bz,bw=b;[aw*bx+ax*bw+ay*bz-az*by,aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw,aw*bw-ax*bx-ay*by-az*bz]
end
def rotate(q,v);x,y,z,w=q;a=qmul(q,v+[0]);qmul(a,[-x,-y,-z,w])[0,3];end
def interp(rows,t,xyzkey,qkey)
 a=rows.select{|r|r['source_ns']<=t}.max_by{|r|r['source_ns']};b=rows.select{|r|r['source_ns']>=t}.min_by{|r|r['source_ns']};raise "No bracket #{t}" unless a&&b
 raise "Wide bracket #{t}" unless t-a['source_ns']<=50000000&&b['source_ns']-t<=50000000
 f=a['source_ns']==b['source_ns'] ? 0.0 : (t-a['source_ns']).to_f/(b['source_ns']-a['source_ns'])
 pa=a.fetch(xyzkey);pb=b.fetch(xyzkey);qa=a.fetch(qkey);qb=b.fetch(qkey);qb=qb.map{|v|-v} if qa.zip(qb).sum{|x,y|x*y}<0
 dot=[[qa.zip(qb).sum{|x,y|x*y},-1.0].max,1.0].min;theta=Math.acos(dot)
 q=theta.abs<1e-12 ? qa : qa.zip(qb).map{|x,y|(Math.sin((1-f)*theta)*x+Math.sin(f*theta)*y)/Math.sin(theta)}
 raise 'Invalid interpolation input' unless [pa,pb].all?{|v|v.size==3&&v.all?{|x|x.is_a?(Numeric)&&x.finite?}}&&[qa,qb].all?{|v|v.size==4&&v.all?{|x|x.is_a?(Numeric)&&x.finite?}&&(v.sum{|x|x*x}-1).abs<1e-6}
 norm=Math.sqrt(q.sum{|v|v*v});q.map!{|v|v/norm}
 {xyz:pa.zip(pb).map{|x,y|x+(y-x)*f},q:q,brackets_ns:[a['source_ns'],b['source_ns']]}
end
j=JSON.parse(File.read(File.join(out,'bag-decoded.json')));run=j.fetch('run')
mapodom=j['tf'].select{|r|r['frame']=='map'&&r['child']=='odom'}
odombase=j['tf'].select{|r|r['frame']=='odom'&&r['child']=='base_link'}
j['static'].group_by{|r|r['child']}.each{|child,rows|raise "Conflicting static TF #{child}" unless rows.map{|r|r.slice('frame','translation','quaternion')}.uniq.size==1}
static=j['static'].to_h{|r|[r['child'],r]};rplidar=static.fetch('rplidar_link');shell=static.fetch('shell_link')
lidar_xyz=shell['translation'].zip(rplidar['translation']).map{|a,b|a+b};lidar_q=rplidar['quaternion']
raise 'Unexpected lidar chain' unless rplidar['frame']=='shell_link'&&shell['frame']=='base_link'&&shell['quaternion']==[0.0,0.0,0.0,1.0]
records=[]
j['scans'].each do |s|
 t=s['source_ns']
 n=interp(j['native'],t,'xyz','q');ob=interp(odombase,t,'translation','quaternion')
 # AMCL publishes map<-odom 1s into the future; wider bracketing is intentional
 # for this edge only. Actual values around t are inspected, never extrapolated.
 raise 'Nonplanar odometry TF' unless ob[:q][0].abs<1e-10&&ob[:q][1].abs<1e-10&&ob[:xyz][2].abs<1e-10
 a=mapodom.select{|r|r['source_ns']<=t}.max_by{|r|r['source_ns']};b=mapodom.select{|r|r['source_ns']>=t}.min_by{|r|r['source_ns']};raise 'No map/odom brackets' unless a&&b
 raise 'Nonplanar map/odom TF' unless [a,b].all?{|r|r['quaternion'][0].abs<1e-10&&r['quaternion'][1].abs<1e-10&&r['translation'][2].abs<1e-10}
 f=a['source_ns']==b['source_ns'] ? 0.0 : (t-a['source_ns']).to_f/(b['source_ns']-a['source_ns']);myaw=yaw(a['quaternion'])+wrap(yaw(b['quaternion'])-yaw(a['quaternion']))*f
 mxy=a['translation'].zip(b['translation']).map{|x,y|x+(y-x)*f};ro=rotate([0,0,Math.sin(myaw/2),Math.cos(myaw/2)],ob[:xyz]);virtual_base=mxy.zip(ro).map{|x,y|x+y};virtual_yaw=wrap(myaw+yaw(ob[:q]))
 virtual_lidar=virtual_base.zip(rotate([0,0,Math.sin(virtual_yaw/2),Math.cos(virtual_yaw/2)],lidar_xyz)).map{|x,y|x+y}
 nq=n[:q];native_lidar=n[:xyz].zip(rotate(nq,lidar_xyz)).map{|x,y|x+y};physical_lidar_q=qmul(nq,lidar_q)
 hits={virtual:[],native_planar:[],native_physical:[],floor_projected:[]};endpoints=[]
 stride=1 # Prospective diagnostic: every actual source ray, never duplicated
 s['ranges'].each_with_index do |range,i|
  next unless i%stride==0&&range.is_a?(Numeric)&&range.finite?&&range>=[0.1,s['range_min']].max&&range<=[30.0,s['range_max']].min
  angle=s['angle_min']+i*s['angle_increment'];v=[range*Math.cos(angle),range*Math.sin(angle),0]
  vpoint=virtual_lidar.zip(rotate([0,0,Math.sin((virtual_yaw+yaw(lidar_q))/2),Math.cos((virtual_yaw+yaw(lidar_q))/2)],v)).map{|x,y|x+y}
  nplanar=n[:xyz].zip(rotate([0,0,Math.sin(yaw(nq)/2),Math.cos(yaw(nq)/2)],lidar_xyz)).map{|x,y|x+y};np=nplanar.zip(rotate([0,0,Math.sin((yaw(nq)+yaw(lidar_q))/2),Math.cos((yaw(nq)+yaw(lidar_q))/2)],v)).map{|x,y|x+y}
  pp=native_lidar.zip(rotate(physical_lidar_q,v)).map{|x,y|x+y}
  hits[:virtual]<<vpoint[0,2];hits[:native_planar]<<np[0,2];hits[:native_physical]<<pp[0,2];hits[:floor_projected]<<pp[0,2] if pp[2].abs<=0.01
  endpoints<<{index:i,range:range,physical_xyz:pp,virtual_xy:vpoint[0,2]}
 end
 pitch=Math.asin([[2*(nq[3]*nq[1]-nq[2]*nq[0]),-1].max,1].min)
 records<<{source_ns:t,source_ray_count:s['ranges'].size,evaluated_stride:stride,virtual_map_base_xyz:virtual_base,virtual_map_base_yaw:virtual_yaw,native:n,odombase_brackets_ns:ob[:brackets_ns],pitch_deg:pitch*180/Math::PI,map_base_horizontal_error_m:Math.hypot(virtual_base[0]-n[:xyz][0],virtual_base[1]-n[:xyz][1]),map_base_yaw_error_rad:wrap(virtual_yaw-yaw(nq)).abs,mapodom_brackets:[a,b].map{|r|r.slice('source_ns','receipt_ns','translation','quaternion')},hits:hits,physical_lidar_xyz:native_lidar,finite_stride_hits:endpoints.size,ground_plane_endpoints_within_1cm:endpoints.count{|r|r[:physical_xyz][2].abs<=0.01},endpoint_height_bounds_m:endpoints.map{|r|r[:physical_xyz][2]}.minmax,endpoints:endpoints}
end
File.write(File.join(out,'paired-geometry.json'),JSON.pretty_generate({scope:'Offline exact-source diagnostic only; incomplete captures are not acceptance',run:run,lidar_mount_xyz:lidar_xyz,lidar_mount_q:lidar_q,records:records})+"\n")
records.select{|r|[34602000000,35202000000,36600000000,36900000000,37002000000,37500000000].include?(r[:source_ns])}.each{|r|puts JSON.generate(r.reject{|k,_|%i[hits endpoints mapodom_brackets].include?k})}
