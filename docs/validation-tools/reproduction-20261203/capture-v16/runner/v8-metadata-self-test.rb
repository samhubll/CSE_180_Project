# Actual CLOSED short-format metadata + synthetic negative variants. No transport.
require 'yaml';require 'json'
pth=File.join(__dir__,'capture.rb');eval(File.read(pth).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,pth)
n=0;cases=[];check=lambda{|name,&b|raise "FAILED #{name}" unless b.call;n+=1;cases<<name};reject=lambda{|name,&b|ok=false;begin;b.call;rescue StandardError;ok=true;end;check.call(name){ok}}
a=YAML.safe_load(File.read(File.join(__dir__,'actual-closed-format-metadata.yaml')),aliases:false).fetch('rosbag2_bagfile_information')
check.call('ACTUAL installed FILE/originaldb3 metadata compression map accepted'){compressed_sqlite_file_profile!(a)}
reject.call('ACTUAL stationary noSearch metadata is NOT full14 topic PASS'){raw_image_bag_profile!(a)}
check.call('lowercase equivalent file accepted'){compressed_sqlite_file_profile!(a.merge('compression_mode'=>'file'))}
reject.call('message mode rejected'){compressed_sqlite_file_profile!(a.merge('compression_mode'=>'MESSAGE'))}
reject.call('nil mode rejected'){compressed_sqlite_file_profile!(a.merge('compression_mode'=>nil))}
reject.call('wrong format rejected'){compressed_sqlite_file_profile!(a.merge('compression_format'=>'none'))}
reject.call('uncompressed artifact rejected'){compressed_sqlite_file_profile!(a.merge('relative_file_paths'=>['raw-bag_0.db3']))}
reject.call('wrong file mapping rejected'){compressed_sqlite_file_profile!(a.merge('files'=>[{'path'=>'other_0.db3'}]))}
reject.call('missing file rows rejected'){compressed_sqlite_file_profile!(a.merge('files'=>[]))}
reject.call('duplicate artifact paths rejected'){compressed_sqlite_file_profile!(a.merge('relative_file_paths'=>a['relative_file_paths']*2,'files'=>a['files']*2))}
check.call('equivalent alreadycompressed file record accepted'){compressed_sqlite_file_profile!(a.merge('files'=>[{'path'=>a['relative_file_paths'][0]}]))}
File.write(File.join(__dir__,'v8-metadata-self-test.json'),JSON.pretty_generate({'scope'=>'Closed actual compression-metadata shape only + synthetic negative mutations; no full acceptance','checks_passed'=>n,'cases'=>cases,'actual_format_metadata_compression_shape_accepted'=>true,'actual_format_full14_contract_pass'=>false,'live_ROS_or_Gazebo_called'=>false})+"\n")
puts "#{n} compression-metadata checks passed; actual short cohort remains NOT full14 PASS"
