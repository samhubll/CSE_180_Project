# Pure synthetic log separation and real source-condition checks; no ROS or live run.
require 'json';require 'tmpdir'
base=File.expand_path(__dir__);old=File.read('/tmp/cse180-full-default-v15-depth10-lineage-20261203/runner/capture.rb');current=File.read(base+'/runner/capture.rb');wrapper=File.read('/MRTP/CSE180/src/CSE_180_Project/scripts/run-mission.sh');checks=[]
ck=lambda{|name,value|raise 'FAIL '+name unless value;checks<<{name:name,passed:true}}
ck.call('actual wrapper redirects Search to mission_output.mission.log',wrapper.include?('>"$mission_output.mission.log" 2>&1 &'))
ck.call('wrapper tails only final five lines after Search termination',wrapper.include?('tail -n 5 "$mission_output.mission.log"')&&wrapper.index('wait "$owned_mission"')<wrapper.index('tail -n 5 "$mission_output.mission.log"'))
start="  wait_for.call(30, 'actual current Search depth10 startup configuration') do\n"
oldbody=old.split(start,2).last.split("\n  end",2).first
newbody=current.split(start,2).last.split("\n  end",2).first
restored=current.sub("log = mission_path + '.mission.log'","log = File.join(jobs['mission'].directory, 'launch.log')").sub("File.read(mission_path + '.mission.log').include?('usable depth=0.3..10.0m')","File.read(File.join(jobs['mission'].directory,'launch.log')).include?('usable depth=0.3..10.0m')").gsub('full-default74-depth10-evidence-v16','full-default74-depth10-evidence-v15').sub('capture v16/current-depth10 lineage','capture v15/current-depth10 lineage')
ck.call('capture behavior bytes restore EXACTLY excluding two log paths and plan labels',restored==old)
ck.call('startup wall bound remains exactly30',current.include?(start))
ck.call('no old mission-owner log reference remains in either depth predicate',!current.include?("log = File.join(jobs['mission'].directory, 'launch.log')")&&!current.include?("File.read(File.join(jobs['mission'].directory,'launch.log')).include?('usable depth=0.3..10.0m')"))
Dir.mktmpdir('v16-logpath-SYNTHETIC-') do |temp|
 owner=File.join(temp,'mission-owner');Dir.mkdir(owner);mission_path=File.join(temp,'mission.json');jobs={'mission'=>Struct.new(:directory).new(owner)};launch=File.join(owner,'launch.log')
 File.write(launch,"Running full mission; result: #{mission_path}\nLog: #{mission_path}.mission.log\nSource identity: 9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82\n")
 File.write(mission_path+'.mission.log','Perception ready; usable depth=0.3..10.0m; merge=0.6m, confirm=2 distinct images')
 ck.call('old startup predicate rejects real split-log layout',eval(oldbody,binding)==false)
 ck.call('v16 startup predicate accepts Search log while owner only has wrapper preamble',eval(newbody,binding)==true)
 oldfinal=old.lines.find{|l|l.include?("raise 'Actual Search startup maxdepth10 missing'")}.strip.sub(/\Araise .* unless /,'')
 newfinal=current.lines.find{|l|l.include?("raise 'Actual Search startup maxdepth10 missing'")}.strip.sub(/\Araise .* unless /,'')
 ck.call('old postterminal depth check also rejects same separated logs',eval(oldfinal,binding)==false)
 ck.call('v16 final mandatory depth check reads Search log',eval(newfinal,binding)==true)
 File.write(mission_path+'.mission.log','Perception ready; usable depth=0.3..100.0m; merge=0.6m')
 ck.call('wrong100m cap refused',eval(newbody,binding)==false&&eval(newfinal,binding)==false)
 File.unlink(mission_path+'.mission.log');ck.call('missing Search log never passes startup',eval(newbody,binding)==false)
 # Exact unchanged source precondition, evaluated with synthetic methods only.
 condition=current.lines.find{|l|l.include?("raise 'Source changed before motion' unless")}.split(' unless ',2).last.strip
 scope=Object.new;scope.define_singleton_method(:current_identity){'wrong-source'};scope.define_singleton_method(:verified_alive){|_|true}
 ck.call('wrong source refused by unchanged actual pre-motion source condition',scope.instance_eval{identity='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82';detector_token={};eval(condition,binding)}==false)
end
puts JSON.pretty_generate({scope:'Pure synthetic logs and unchanged real predicates; no active run/SQL/ROS/control/build',checks_passed:checks.size,checks:checks,actual_v16_run:false,acceptance_PASS_claimed:false})
