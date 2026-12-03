begin
require 'json'
record=JSON.parse(File.read(ARGV[0]));pid=record.fetch('pid');x=File.read('/proc/'+pid.to_s+'/stat').split(') ',2).last.split
exit 1 unless x[19]==record.fetch('start_ticks') && !%w[Z X].include?(x[0]) && File.stat('/proc/'+pid.to_s).uid==Process.euid
Process.kill(ARGV[1]=='0' ? 0 : ARGV[1],pid)
rescue Errno::ENOENT,Errno::ESRCH
 exit 1
end
