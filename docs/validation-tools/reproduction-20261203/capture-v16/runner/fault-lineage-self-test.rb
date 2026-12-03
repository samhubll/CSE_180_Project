# Synthetic policy/owner checks only; never inspects actual future/active retry.
require 'tmpdir';require 'json';require 'digest';require 'yaml'
p=__dir__+'/capture.rb';eval(File.read(p).split('# Do not run this template until',2).first,TOPLEVEL_BINDING,p)
cid='a'*64;checks=[]
check=lambda{|name,&b|raise 'FAIL '+name unless b.call;checks<<name}
reject=lambda{|name,&b|failed=false;begin;b.call;rescue StandardError;failed=true;end;check.call(name){failed}}
rows=%w[F7-service F7-sigint F5 F6-covariance].map{|profile|{'profile'=>profile,'fault_gate_pass'=>true,'BASIC4_subset'=>true,'declared_index'=>4,'errors'=>[],'strict_case_proof'=>{'pass'=>true,'checks'=>{'real_guard'=>true}}}}
rows+=[{'profile'=>'F1','fault_gate_pass'=>false,'errors'=>['Current BASIC runner exit not zero']},{'profile'=>'F2','fault_gate_pass'=>false,'errors'=>['Unperformed/missing declared case']}]
s={'source_identity'=>cid,'batch_owner_exit'=>1,'batch_exit'=>1,'BASIC4_subset_pass'=>true,'all_six_current_batch_fault_gates_pass'=>false,'SQL_opened'=>false,'cases'=>rows};m={'source_identity'=>cid,'all_six_pass'=>false}
check.call('actual exit1/fourpass/F1incomplete/F2unrun distinction accepted'){CurrentFaultLineage.original_summary!(m,s,cid)}
%w[batch_owner_exit batch_exit].each{|key|reject.call('original '+key+' cannotbe rewritten0'){CurrentFaultLineage.original_summary!(m,s.merge(key=>0),cid)}}
reject.call('subset cannot become allsix'){CurrentFaultLineage.original_summary!(m,s.merge('all_six_current_batch_fault_gates_pass'=>true),cid)}
reject.call('manifest allsix cannotbe rewritten'){CurrentFaultLineage.original_summary!(m.merge('all_six_pass'=>true),s,cid)}
reject.call('wrong original source refused'){CurrentFaultLineage.original_summary!(m,s.merge('source_identity'=>'b'*64),cid)}
%w[F1 F2].each do|profile|
 bad=Marshal.load(Marshal.dump(s));bad['cases'].find{|r|r['profile']==profile}['fault_gate_pass']=true
 reject.call('old '+profile+' maynot be relabelled PASS'){CurrentFaultLineage.original_summary!(m,bad,cid)}
end
bad=Marshal.load(Marshal.dump(s));bad['cases'][0]['declared_index']=0
reject.call('original actualindex4 cannot reverttooldprospectiveindex0'){CurrentFaultLineage.original_summary!(m,bad,cid)}
Dir.mktmpdir('fault-lineage-SYNTHETIC-') do|d|
 {'final.exit'=>'1','live-survivor-count'=>'0','session.ready'=>'99999100 1 99999100','owner.pid'=>'99999101','owner.start_ticks'=>'1','process-events.tsv'=>'','survivors.tsv'=>''}.each{|name,value|File.write(d+'/'+name,value)}
 check.call('explicit original owner1 retired accepted'){CurrentFaultLineage.owner!(d,1).size==6}
 reject.call('retry owner0 requirement cannot acceptoriginal1'){CurrentFaultLineage.owner!(d,0)}
 File.write(d+'/final.exit','0');check.call('explicit retry owner0 retired accepted'){CurrentFaultLineage.owner!(d,0).size==6}
 File.write(d+'/live-survivor-count','1');reject.call('survivor receiptrefused'){CurrentFaultLineage.owner!(d,0)};File.write(d+'/live-survivor-count','0')
 live=File.read('/proc/self/stat').split(') ',2).last.split;File.write(d+'/process-events.tsv',"discovered pid=#{Process.pid} start=#{live[19]} ppid=1 sid=1 uid=0\n")
 reject.call('actual discovered live descendant refused'){CurrentFaultLineage.owner!(d,0)}
end
f=read_json(__dir__+'/../freeze.depth10.DRAFT-NOT-READY.json')
reject.call('supplied false approvals refuse before actualretry access'){reviewed_independent_default_context!(f,cid,IndependentFullDefault::WORLD+'/detector-owner')}
File.write(__dir__+'/fault-lineage-self-test.json',JSON.pretty_generate({scope:'Synthetic lineage/owner predicates only; no live/actualretry/SQL/control',passed:checks.size,checks:checks,acceptance_PASS:false})+"\n")
puts JSON.generate(passed:checks.size,actual_retry_read:false)
