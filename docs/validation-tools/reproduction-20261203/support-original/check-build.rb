require 'json';require 'digest';require 'open3'
b=File.expand_path(__dir__);tools=JSON.parse(File.read(b+'/runtime-tools.json'));cid=tools.fetch('parent_source_identity')
%w[ELF_SHA256 actual_build_receipts actual_private_build_artifacts].each{|group|tools.fetch(group).each{|p,h|raise 'Pinned current build/tool changed: '+p unless File.file?(p)&&Digest::SHA256.file(p).hexdigest==h}}
c=JSON.parse(File.read('/tmp/cse180-depth10-current-build-receipt-view-20261203/command-results.json'));d=JSON.parse(File.read('/tmp/cse180-depth10-current-build-receipt-view-20261203/derivation.json'))
raise 'Current build/test receipt failed/stale' unless %w[build env test search detector install].all?{|k|c[k]==0}&&c['source_identity_unchanged']==true&&d['source_identity']==cid
x,status=Open3.capture2('ruby','/MRTP/CSE180/src/CSE_180_Project/scripts/acceptance-results.rb','--identity');raise 'Current source changed' unless status.success?&&x.strip==cid
p=JSON.parse(File.read('/tmp/cse180-e7-long-view-depth10-9df-prep-20261203/build-evidence.json'));raise 'Private build wrong/unqualified' unless p['actual_complete_script_exit']==0&&p['existing_synthetic_policy_checks_passed']==261&&p['production_parent_source_identity']==cid&&p['private_variant_source_identity']==tools['E6_private_variant']&&p['compiled_source_max_depth_default_m']==10.0
puts JSON.generate({source_identity:cid,actual_current_build_receipts_verified:true,actual_private_build_verified:true,live_E5E6_PASS_claimed:false})
