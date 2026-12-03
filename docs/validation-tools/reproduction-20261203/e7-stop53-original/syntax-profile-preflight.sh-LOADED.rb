b=ARGV[0];sid=File.read('/tmp/cse180-validation/20261203-a956-resumed-world-01/warehouse/session.ready').split.last
lib=File.realpath('/MRTP/CSE180/install/search/lib/libstable_goal_checker.so')
rows=Dir.glob('/proc/[0-9]*/stat').filter_map do|p|
 begin
  x=File.read(p).split(') ',2).last.split;next unless x[3]==sid
  pid=p.split('/')[2];matches=File.readlines('/proc/'+pid+'/maps').select{|l|l.include?(lib)};next if matches.empty?
  {pid:pid.to_i,start_ticks:x[19],argv:File.binread('/proc/'+pid+'/cmdline').split(0.chr),mapped_library_lines:matches}
 rescue Errno::ENOENT,Errno::EACCES;nil;end
end
abort 'Stable plugin library not loaded in exactly one owned process' unless rows.size==1
text=File.read(b+'/settle-duration-descriptor.txt');abort 'Settle duration not actually read only' unless text.match?(/Read only:\s*true/i)
File.write(b+'/goal-checker-runtime.json',JSON.pretty_generate({owned_world_session:sid,library:lib,sha256:Digest::SHA256.file(lib).hexdigest,settle_duration_read_only:true,processes:rows})+"\n")
