require 'json';require 'yaml'
conversion=File.expand_path(ARGV.fetch(0));raise 'Conversion receipt not0' unless File.read(conversion+'/convert.exit').strip=='0'
m=YAML.safe_load(File.read(conversion+'/uncompressed/metadata.yaml')).fetch('rosbag2_bagfile_information');raise 'Derivative compressed' unless m['compression_mode'].to_s.empty?&&m['compression_format'].to_s.empty?
paths=m.fetch('relative_file_paths').map{|p|raise 'Unsafe derivative path' unless File.basename(p)==p&&p.end_with?('.db3');conversion+'/uncompressed/'+p};selected=paths.to_h{|p|s=File.stat(p);[[s.dev,s.ino],p]}
Dir.glob('/proc/[0-9]*/fd/*').each do |fd|
 begin
  x=File.stat(fd);next unless selected.key?([x.dev,x.ino]);flags=File.read(fd.sub('/fd/','/fdinfo/')).lines.find{|l|l.start_with?('flags:')}.split.last.to_i(8);raise 'Derivative still writable '+fd unless flags&3==0
 rescue Errno::ENOENT,Errno::EACCES,Errno::ESRCH;end
end
puts JSON.generate({scope:'Closed derivative inode/writer guard before SQLite read',conversion_exit:0,derivative_parts:paths.size,writer_fds:0,SQL_opened_by_guard:false})
