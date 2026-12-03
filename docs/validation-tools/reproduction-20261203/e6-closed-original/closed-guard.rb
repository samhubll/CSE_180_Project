require 'json';require 'fileutils'
RUN='/tmp/cse180-validation/20261203-depth10-E6-close-pair-02'.freeze
OWNER=RUN+'/driver-owner'
def retired!(pid,ticks)
 text=File.read('/proc/'+Integer(pid).to_s+'/stat');fields=text[(text.rindex(')')+2)..].split
 raise "Exact owned PID/start still active #{pid}/#{ticks}" if fields[19]==ticks.to_s&&!%w[Z X].include?(fields[0])
rescue Errno::ENOENT,Errno::ESRCH
end
raise 'Missing final owner receipts' unless File.read(OWNER+'/final.exit').strip=='0'&&File.read(OWNER+'/live-survivor-count').strip=='0'&&File.read(RUN+'/driver.exit').strip=='0'
retired!(File.read(OWNER+'/owner.pid').strip,File.read(OWNER+'/owner.start_ticks').strip)
session=File.read(OWNER+'/session.ready').split;raise 'No exact session token' unless session.size>=2;retired!(session[0],session[1])
files=Dir.glob(RUN+'/**/*',File::FNM_DOTMATCH).select{|p|File.file?(p)}
tokens=files.select{|p|p.end_with?('.token.json')};raise 'Missing six declared child tokens' unless %w[recorder native camera source-safety-v2 hold stopped-odom].all?{|n|tokens.include?(RUN+'/'+n+'.token.json')}
tokens.each{|p|j=JSON.parse(File.read(p));retired!(j.fetch('pid'),j.fetch('start_ticks'))}
# The owned-session ledger includes descendants, not only six direct children.
ledgers=files.select{|p|File.basename(p).match?(/(?:process|pid|token|member|descend)/)}
# Parse every JSON ledger schema only if its rows expose exact pid/start pairs.
ledger_tokens=[]
walk=lambda{|j|case j;when Hash;pid=j['pid']||j['owner_pid'];ticks=j['start_ticks']||j['owner_start_ticks']||j['start'];ledger_tokens<<[pid,ticks] if pid&&ticks;j.values.each{|v|walk.call(v)};when Array;j.each{|v|walk.call(v)};end}
ledgers.select{|p|p.end_with?('.json','.jsonl')}.each{|p|begin;File.readlines(p).each{|l|walk.call(JSON.parse(l))};rescue JSON::ParserError;begin;walk.call(JSON.parse(File.read(p)));rescue JSON::ParserError;end;end}
File.foreach(OWNER+'/process-events.tsv'){|line|m=line.match(/discovered pid=(\d+) start=(\d+)/);ledger_tokens<<[Integer(m[1]),m[2]] if m}
ledger_tokens.uniq.each{|pid,ticks|retired!(pid,ticks)}
selected=files.to_h{|p|s=File.stat(p);[[s.dev,s.ino],p]};writers=[]
Dir.glob('/proc/[0-9]*/fd/*').each do |fd|
 begin
  s=File.stat(fd);next unless selected.key?([s.dev,s.ino]);line=File.readlines(fd.sub('/fd/','/fdinfo/')).find{|x|x.start_with?('flags:')};raise 'Missing FD flags' unless line
  writers<<{fd:fd,path:selected[[s.dev,s.ino]]} unless line.split.last.to_i(8)&3==0
 rescue Errno::ENOENT,Errno::ESRCH,Errno::EACCES;end
end
raise 'Selected canonical inode writable '+writers.inspect unless writers.empty?
puts JSON.pretty_generate({scope:'Exact whole closed E6 case PID/start and canonical inode guard before any payload hash/copy/SQL',run:RUN,owner:OWNER,owner_final_exit:0,driver_exit:0,live_survivors:0,direct_child_tokens:tokens.size,ledger_tokens:ledger_tokens.uniq.size,selected_files:files.size,selected_inodes:selected.size,writable_fds:0,closed_guard_pass:true,SQL_opened:false})
