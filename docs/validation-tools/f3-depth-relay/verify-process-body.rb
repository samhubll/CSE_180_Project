 p=process_row(ARGV.fetch(0)); expected=read_json(ARGV.fetch(1));abort 'PID was reused' unless p[:pid]==expected.fetch('pid')&&p[:start_ticks]==expected.fetch('start_ticks');abort 'Zombie process' if p[:state]=='Z'
 role=ARGV.fetch(2);argv=p[:argv]
 okay=case role
 when 'detector';argv.any?{|s|s.end_with?('/install/detector/lib/detector/detector')}
 when 'depth'; File.realpath(argv.first.to_s)==ENV.fetch('CSE180_F3_RELAY_EXECUTABLE') && File.realpath("/proc/#{p.fetch(:pid)}/exe")==ENV.fetch('CSE180_F3_RELAY_EXECUTABLE') && Digest::SHA256.file("/proc/#{p.fetch(:pid)}/exe").hexdigest==ENV.fetch('CSE180_F3_RELAY_SHA256')
 when 'mission';argv.any?{|s|s.end_with?('/install/search/lib/search/search')}
 else;false
 end
 abort "Unexpected #{role} process" unless okay
