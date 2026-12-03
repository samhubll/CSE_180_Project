# Synthetic closed-metadata checks only. No runtime/preflight/transport launched.
require 'json'
source=File.join(__dir__,'capture.rb');eval(File.read(source).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,source)
p=0
check=lambda{|name,&b|raise "FAILED #{name}" unless b.call;p+=1}
reject=lambda{|name,&b|rejected=false;begin;b.call;rescue StandardError;rejected=true;end;check.call(name){rejected}}
base={'storage_identifier'=>'sqlite3','compression_mode'=>'file','compression_format'=>'zstd','relative_file_paths'=>['x.db3.zstd'],'files'=>[{'path'=>'x.db3'}],'topics_with_message_count'=>TOPICS.map{|t|{'topic_metadata'=>{'name'=>t},'message_count'=>1}}}
check.call('14unique topics'){TOPICS.size==14&&TOPICS.uniq.size==14}
check.call('correct file-zstd closed metadata accepted'){raw_image_bag_profile!(base)}
%w[/rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info].each do |topic|
 bad=Marshal.load(Marshal.dump(base));bad['topics_with_message_count'].reject!{|r|r['topic_metadata']['name']==topic};reject.call("missing #{topic}"){raw_image_bag_profile!(bad)}
end
reject.call('wrong mode'){raw_image_bag_profile!(base.merge('compression_mode'=>'message'))}
reject.call('wrong format'){raw_image_bag_profile!(base.merge('compression_format'=>'none'))}
reject.call('uncompressed suffix'){raw_image_bag_profile!(base.merge('relative_file_paths'=>['x.db3']))}
reject.call('empty file list'){raw_image_bag_profile!(base.merge('relative_file_paths'=>[]))}
puts JSON.generate({'scope'=>'synthetic offline closed-metadata tests only','checks_passed'=>p,'live_format_tested'=>false})
