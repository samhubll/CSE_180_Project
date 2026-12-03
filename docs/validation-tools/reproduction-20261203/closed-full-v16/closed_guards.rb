require 'json';require 'yaml';require 'digest';require 'fileutils'
FULL_CID='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
def e7_pin(p);{path:File.expand_path(p),bytes:File.size(p),sha256:Digest::SHA256.file(p).hexdigest};end
def retired!(pid,ticks)
 begin
  text=File.read('/proc/'+Integer(pid).to_s+'/stat');x=text[(text.rindex(')')+2)..].split
  raise 'Exact owned job/driver still alive' if x[19]==ticks.to_s&&!%w[Z X].include?(x[0])
 rescue Errno::ENOENT;end
end
def known_tokens_retired!(owner)
 path=owner+'/process-events.tsv';raise 'Actual ownership discovery ledger missing' unless File.file?(path)
 File.foreach(path){|line|m=/discovered pid=(\d+) start=(\d+)/.match(line);retired!(m[1],m[2]) if m}
 raise 'Actual closed survivor ledger nonempty' if File.file?(owner+'/survivors.tsv')&&File.size(owner+'/survivors.tsv')>0
end
def e7_closed!(run)
 raise 'Missing driver.exit or mission.exit' unless File.file?(run+'/driver.exit')&&File.file?(run+'/mission.exit')
 jobs=JSON.parse(File.read(run+'/driver-job-exits.json'));raise 'Wrong jobset' unless (%w[bag camera cohort mission native]-jobs.keys).empty?
 jobs.each do |name,j|
  receipt=run+'/'+name+'.exit.json';receipt=run+'/stopped-odom.exit.json' if !File.file?(receipt)&&%w[stop_odometry stopped-odom].include?(name)
  d=JSON.parse(File.read(receipt));raise 'Job receipt mismatch' unless d==j
  %w[owner_process_exit final_exit live_survivors owner_pid owner_start_ticks].each{|k|raise 'Missing job receipt '+k if d[k].nil?}
  raise 'Owned survivors or aliveowner' unless d['live_survivors']==0&&d.key?('owner_still_verified_alive')&&[false,nil].include?(d['owner_still_verified_alive'])
  retired!(d['owner_pid'],d['owner_start_ticks'])
  owners=Dir.glob(run+'/owners/*').select{|o|File.file?(o+'/owner.pid')&&Integer(File.read(o+'/owner.pid'))==d['owner_pid']};raise 'Missing/ambiguous exactowner directory' unless owners.size==1;owner=owners.first;raise 'Owner final receipt mismatch' unless Integer(File.read(owner+'/final.exit'))==d['final_exit']&&Integer(File.read(owner+'/live-survivor-count'))==0
  retired!(Integer(File.read(owner+'/owner.pid')),File.read(owner+'/owner.start_ticks').strip)
  ready=File.read(owner+'/session.ready').split;retired!(ready[0],ready[1]);known_tokens_retired!(owner)
 end
 raise 'Raw bag nonzeroexit; no SQL allowed' unless jobs['bag']['final_exit']==0&&jobs['bag']['owner_process_exit']==0
 m=JSON.parse(File.read(run+'/mission.json'));p=JSON.parse(File.read(run+'/protocol.json'))
 raise 'Wrong current DEFAULT74/592 protocol' unless m['source_identity']==FULL_CID&&m['mode']=='full'&&m['waypoints_required']==74&&m['views_required']==592&&p['production_identity']==FULL_CID&&p['mode']=='full'&&p['capture_plan_id']=='full-default74-depth10-evidence-v16'&&p['route_waypoints']==74&&p['views']==592&&p['scenario_id']=='default-world'&&p['camera_positive_only']==true&&p.dig('representative_cohort','duration_wall_sec')==1800
 binding=JSON.parse(File.read(File.join(__dir__,'capture-binding.json')));cap=binding.fetch('capture_manifest');raise 'Frozen v16 capture manifest hash differs' unless Digest::SHA256.file(cap.fetch('path')).hexdigest==cap.fetch('sha256')
 expected=binding.fetch('capture_program');raise 'Protocol does not bind exact v16 capture source/hash' unless binding['capture_plan_id']==p['capture_plan_id']&&p.fetch('source_and_binary_artifacts').any?{|r|r['path']==expected['path']&&r['sha256']==expected['sha256']}
 ds=JSON.parse(File.read(run+'/aggregate.json'));raise 'Current full aggregate lineage/jobs mismatch' unless ds['source_identity']==FULL_CID&&ds['capture_plan_id']==p['capture_plan_id']&&ds['scenario_id']=='default-world'&&ds['recorders']==jobs&&ds['final_acceptance_pass_claimed']==false&&Integer(File.read(run+'/driver.exit'))==ds['aggregate_return_code']
 raise 'Actual mission owner exit differs' unless Integer(File.read(run+'/mission.exit'))==jobs['mission']['owner_process_exit']
 raise 'Nonterminal mission' unless %w[completed failed cancelled].include?(m['status'])
 outer=run+'-driver-owner';raise 'Outer driver owner not finally retired' unless File.file?(outer+'/final.exit')&&File.read(outer+'/live-survivor-count').strip=='0'&&Integer(File.read(outer+'/final.exit'))==Integer(File.read(run+'/driver.exit'))
 retired!(File.read(outer+'/owner.pid').strip,File.read(outer+'/owner.start_ticks').strip);t=File.read(outer+'/session.ready').split;retired!(t[0],t[1]);known_tokens_retired!(outer)
 # Failed or partial observation cohorts remain analyzable after real closure, never pass automatically.
 selected=(Dir.glob(run+'/**/*')+Dir.glob(outer+'/**/*')).select{|x|File.file?(x)}.to_h{|x|s=File.stat(x);[[s.dev,s.ino],x]}
 Dir.glob('/proc/[0-9]*/fd/*').each do |fd|
  begin
   s=File.stat(fd);next unless selected.key?([s.dev,s.ino]);flags=File.read(fd.sub('/fd/','/fdinfo/')).lines.find{|l|l.start_with?('flags:')}.split.last.to_i(8);raise 'Selected evidence writable: '+fd unless flags&3==0
  rescue Errno::ENOENT,Errno::ESRCH,Errno::EACCES;end
 end
 [m,FULL_CID,{observed:false,scope:'Post-terminal stopped-odom sidecar assessed independently; no inference from cleanup flags'}]
end
if $PROGRAM_NAME==__FILE__
 h,id,stop=e7_closed!(File.expand_path(ARGV.fetch(0)));puts JSON.generate({closed_guard_pass:true,source_identity:id,mission_status:h['status'],driver_exit:Integer(File.read(ARGV[0]+'/driver.exit')),capture_jobs:JSON.parse(File.read(ARGV[0]+'/driver-job-exits.json')),SQL_opened:false})
end
