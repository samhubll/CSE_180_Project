# Static private process helper. No ROS API; only signals exact owned token on request.
require 'json'
def token(path);JSON.parse(File.read(path));end
def state(t)
 p='/proc/'+t.fetch('pid').to_s;return nil unless File.stat(p).uid==Process.euid
 s=File.read(p+'/stat').split(') ',2).last.split
 s[19]==t.fetch('start_ticks').to_s&&!%w[Z X].include?(s[0]) ? s[0] : nil
rescue Errno::ENOENT,Errno::ESRCH
 nil
end
if $PROGRAM_NAME == __FILE__
case ARGV.shift
when 'record'
 p=ARGV[0];s=File.read('/proc/'+p+'/stat').split(') ',2).last.split
 started=ARGV[2].to_s.empty? ? Process.clock_gettime(Process::CLOCK_MONOTONIC) : Float(ARGV[2])
 raise 'Invalid launch monotonic time' unless started.finite?&&started>0&&started<=Process.clock_gettime(Process::CLOCK_MONOTONIC)
 File.write(ARGV[1],JSON.generate({pid:Integer(p),start_ticks:s[19],launch_monotonic_sec:started})+"\n")
when 'signal'
 t=token(ARGV[0]);Process.kill(ARGV[1],t['pid']) if state(t)
when 'wait'
 t=token(ARGV[0]);deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+Float(ARGV[1])
 while state(t)
  abort 'Owned process remained alive after real wall deadline' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline
  sleep 0.1
 end
else;abort 'Usage: process.rb record PID TOKEN | signal TOKEN SIGNAL | wait TOKEN SECONDS'
end
end
