# Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
require '/MRTP/CSE180/src/CSE_180_Project/docs/validation-tools/offline-bag-cdr'
class Cdr
 def image
  h=header;h[:height]=u32;h[:width]=u32;h[:encoding]=string;h[:endian]=take(1).unpack1('C');h[:step]=u32;n=u32;h[:payload]=take(n);h
 end
 def camera
  h=header;h[:height]=u32;h[:width]=u32;h[:distortion_model]=string;h[:d]=Array.new(u32){double};h[:k]=Array.new(9){double};h[:r]=Array.new(9){double};h[:p]=Array.new(12){double};h[:binning_x]=u32;h[:binning_y]=u32
  h[:roi]={x_offset:u32,y_offset:u32,height:u32,width:u32,do_rectify:take(1).unpack1('C')!=0};h
 end
 def array
  h=header;h[:boxes]=Array.new(u32) do
   b=header;b[:hypotheses]=Array.new(u32){j={class_id:string,score:double};43.times{double};j}
   b[:center_x]=double;b[:center_y]=double;b[:theta]=double;b[:size_x]=double;b[:size_y]=double;b[:id]=string;b
  end;h
 end
end
class Cdr
 def full_odometry
  h=header;h[:child]=string;h[:translation]=3.times.map{double};h[:quaternion]=4.times.map{double};h[:pose_covariance]=36.times.map{double};h[:linear_velocity_xyz]=3.times.map{double};h[:angular_velocity_xyz]=3.times.map{double};h[:twist_covariance]=36.times.map{double}
  raise 'Nonfinite recorded odometry' unless (h[:translation]+h[:quaternion]+h[:pose_covariance]+h[:linear_velocity_xyz]+h[:angular_velocity_xyz]+h[:twist_covariance]).all?(&:finite?);h
 end
 def amcl_pose
  h=header;h[:translation]=3.times.map{double};h[:quaternion]=4.times.map{double};h[:covariance]=36.times.map{double};raise 'Nonfinite recorded AMCL' unless (h[:translation]+h[:quaternion]+h[:covariance]).all?(&:finite?);h
 end
end
class Cdr
 def float32;align(4);take(4).unpack1(@little ? 'e' : 'g');end
 def byte_array;n=u32;raise 'Oversize byte sequence' if n>536870912;take(n);end
 def markers
  count=u32;raise 'Oversize markerarray' if count>1024
  Array.new(count) do
   h=header;h[:ns]=string;h[:id]=i32;h[:type]=i32;h[:action]=i32;h[:translation]=3.times.map{double};h[:quaternion]=4.times.map{double};h[:scale]=3.times.map{double};h[:color]=4.times.map{float32};h[:lifetime]=[i32,u32];h[:frame_locked]=take(1).unpack1('C')!=0
   n=u32;raise 'Oversize markerpoints' if n>100000; n.times{3.times{double}};n=u32;raise 'Oversize markercolors' if n>100000;n.times{4.times{float32}}
   h[:texture_resource]=string;header;string;byte_array;n=u32;raise 'Oversize markerUV' if n>100000;n.times{2.times{float32}};h[:text]=string;h[:mesh_resource]=string;string;byte_array;h[:mesh_embedded_materials]=take(1).unpack1('C')!=0;h
  end
 end
end
