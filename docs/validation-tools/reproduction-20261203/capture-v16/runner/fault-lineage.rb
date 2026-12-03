# Strict closed source-evidence lineage. No ROS/control/SQL or evidence mutation.
module CurrentFaultLineage
 ORIGINAL='/tmp/cse180-validation/20261203-depth10-current-basic-batch-01'.freeze
 RETRY='/tmp/cse180-validation/20261203-depth10-unreachable-detector-retry-01'.freeze
 AUDIT_SHA='e50ff4f2befc4da02a040f49fb94056700aee68267710259b2d515c1026a0a79'.freeze
 def self.owner!(directory,expected)
  FreshRuntime.owner_closed!(directory)
  raise 'Actual owned batch terminal differs from explicit lineage' unless File.read(directory+'/final.exit').strip==expected.to_s
  FreshRuntime.dead!(File.read(directory+'/owner.pid').strip,File.read(directory+'/owner.start_ticks').strip)
  ready=File.read(directory+'/session.ready').split;FreshRuntime.dead!(ready.fetch(0),ready.fetch(1))
  events=directory+'/process-events.tsv';raise 'Actual owner discovery ledger missing' unless File.file?(events)
  File.foreach(events){|l|m=/discovered pid=(\d+) start=(\d+)/.match(l);FreshRuntime.dead!(m[1],m[2]) if m}
  raise 'Actual owner survivor ledger not empty' if File.file?(directory+'/survivors.tsv')&&File.size(directory+'/survivors.tsv')>0
  FreshRuntime.no_writers!(directory)
  %w[final.exit live-survivor-count session.ready owner.pid owner.start_ticks process-events.tsv].map{|name|directory+'/'+name}
 end
 def self.original_summary!(manifest,summary,cid)
  raise 'Original batch failure/subset facts were lost or relabelled' unless manifest['source_identity']==cid&&manifest['all_six_pass']==false&&summary['source_identity']==cid&&summary['batch_owner_exit']==1&&summary['batch_exit']==1&&summary['BASIC4_subset_pass']==true&&summary['all_six_current_batch_fault_gates_pass']==false&&summary['SQL_opened']==false
  rows=summary.fetch('cases');%w[F7-service F7-sigint F5 F6-covariance].each do|profile|
   row=rows.find{|x|x['profile']==profile};raise 'Actual independent BASIC4 case review failed' unless row&&row['fault_gate_pass']==true&&row['BASIC4_subset']==true&&row['declared_index']==4&&row['errors']==[]&&row.dig('strict_case_proof','pass')==true&&row.dig('strict_case_proof','checks').values.all?(true)
  end
  f1=rows.find{|x|x['profile']=='F1'};f2=rows.find{|x|x['profile']=='F2'}
  raise 'Original incomplete F1/unrun F2 were relabelled successful' unless f1&&f2&&f1['fault_gate_pass']==false&&f2['fault_gate_pass']==false&&!f1['errors'].empty?&&f2['errors'].any?{|e|e.include?('Unperformed/missing')}
  true
 end
 def self.original_audit!(lineage,cid,directory)
  raise 'Only the actual original batch can supply this subset' unless directory==ORIGINAL
  owner!(directory+'-driver-owner',1);FreshRuntime.no_writers!(directory)
  manifest_path=IndependentFullDefault.pin!(lineage.fetch('original_closed_independent_audit'))
  raise 'Original closed independent audit seal differs' unless Digest::SHA256.file(manifest_path).hexdigest==AUDIT_SHA
  manifest=JSON.parse(File.read(manifest_path));summary_path=IndependentFullDefault.pin!(lineage.fetch('original_closed_independent_summary'));summary=JSON.parse(File.read(summary_path))
  pins=manifest.fetch('artifact_pins');raise 'Original summary is not sealed by actual independent review' unless pins.any?{|p|p['path']==summary_path&&p['sha256']==Digest::SHA256.file(summary_path).hexdigest}
  original_summary!(manifest,summary,cid)
  raise 'Original actual batch.exit must remain1' unless File.read(directory+'/batch.exit').strip=='1'
  # All sealed metadata/source rows remain independently reproducible; no raw SQL.
  pins.each{|p|IndependentFullDefault.pin!(p)}
  {artifacts:[manifest_path,summary_path,directory+'/batch.exit']+pins.map{|p|p['path']},proof:{original_batch_exit:1,original_owner_exit:1,BASIC4_subset_pass:true,original_all_six_pass:false,original_F1_incomplete_retained:true,original_F2_unrun_retained:true}}
 end
 def self.retry!(lineage,cid)
  directory=lineage.fetch('retry_directory');raise 'Wrong NEW current F1/F2 retry root' unless directory==RETRY
  protocol_path=IndependentFullDefault.pin!(lineage.fetch('retry_protocol'));p=JSON.parse(File.read(protocol_path))
  expected=[['F1',4,'F1-retry-01'],['F2',4,'F2-01']]
  raise 'Retry declaration/source/index/bounds differ' unless p['source_identity']==cid&&p['source_history_retirement_bound_wall_sec']==8&&p['compiled_production_source_unchanged']==true&&p['actual_original_failed_batch']==ORIGINAL&&p['actual_original_batch_exit']==1&&p.fetch('sequence').map{|r|r.values_at('profile','index','new_case_name')}==expected
  static=IndependentFullDefault.pin!(lineage.fetch('retry_static_manifest'))
  artifacts=owner!(directory+'-driver-owner',0)+[protocol_path,static];FreshRuntime.no_writers!(directory);proofs=[]
  if File.file?(directory+'/batch.exit')
   raise 'Actual retry batch.exit is nonzero' unless File.read(directory+'/batch.exit').strip=='0';artifacts<<directory+'/batch.exit'
  end
  expected.each do|profile,index,name|
   root=directory+'/'+name;m=JSON.parse(File.read(root+'/manifest.json'))
   raise 'Retry actual source/index or predeclaration mismatch' unless m['source_identity']==cid&&m['profile']==profile&&m['smoke_start_index']==index&&File.mtime(protocol_path)<=File.mtime(root+'/manifest.json')
   verified=CurrentBasicCase.verify!(root,profile,cid);artifacts+=verified[:artifacts];proofs<<verified[:proof]
  end
  FreshRuntime.no_writers!(directory)
  {artifacts:artifacts.uniq,proofs:proofs,closed_wall:File.mtime(directory+'-driver-owner/final.exit'),proof:{source_identity:cid,retry_owner_exit:0,retry_F1_and_F2_strict_current_cases_pass:true,original_batch_exit1_retained:true}}
 end
end
