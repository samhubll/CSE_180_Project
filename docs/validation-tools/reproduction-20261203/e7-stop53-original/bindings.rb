# Pure source/route/one-female contract; no processes, ROS or source changes.
require 'json';require 'digest'
module Stop53Binding
 PARENT='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'.freeze
 VARIANT='d4bbdd25ca1e8bac5ec983eccc5ee32079d4828b4faa554fa9d6c8aed5b55e80'.freeze
 NAME='e7_north_female_20261202'.freeze
 def self.contract!(r)
  raise 'Wrong parent or private variant' unless r['production_parent_source_identity']==PARENT&&r['variant_source_identity']==VARIANT
  raise 'Wrong retained route contract' unless r['smoke_start_index']==52&&r['global_stop']==53&&r['source_xy_gate_m']==0.05
  raise 'Pair readiness cannot approve a one-female run' if r.key?('actual_fixture_native_ids')
  id=r['actual_fixture_native_id'];raise 'Need one actual new nativeID' unless id.is_a?(Integer)&&id>0
  raise 'Cannot approve global coverage' unless r['acceptance_claimed']==false&&r['E7_pass_claimed']==false
  true
 end
 def self.fixture!(f,rows,r)
  contract!(r)
  raise 'Need one actual successful female spawn' unless f['scenario_id']=='e7-north-female'&&f['operation']=='--spawn'&&f['exit_code']==0&&f['native_pose_verification_passed']==true
  wanted=f.dig('plan','expected_added');raise 'Expected exactly the declared female' unless wanted.is_a?(Array)&&wanted.size==1&&wanted.first['model']==NAME
  declared=JSON.parse(File.read('/tmp/cse180-e7-private-fixtures-20261202/private-catalog.json')).fetch('scenarios').find{|x|x['id']=='e7-north-female'}.fetch('truth').first
  raise 'Fixture pose changed from validation catalog' unless %w[x y z yaw].all?{|k|wanted.first[k]==declared[k]}
  template=f.dig('plan','template');raise 'Wrong female source model' unless template.is_a?(Hash)&&template['sha256']=='70a3a24f3b80f6bbd780a05a5a2c10d974e2928bbc50427bb54fcbb000b05222'
  raise 'Fixture placement tolerances loosened' unless f.dig('plan','placement_tolerance_m')==0.01&&f.dig('plan','yaw_tolerance_rad')==0.01
  matches=rows.select{|x|x['name']==NAME};raise 'Actual new female ID does not match readback' unless matches.size==1&&matches.first['id']==r['actual_fixture_native_id']
  p=matches.first;xyz=%w[x y z].map{|k|Float(p.fetch('position').fetch(k,0.0))};q=%w[x y z w].map{|k|Float(p.fetch('orientation').fetch(k,0.0))};raise 'Invalid actual fixture pose' unless (xyz+q).all?(&:finite?)&&(q.sum{|x|x*x}-1).abs<1e-6
  yaw=Math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2]));d=Math.sqrt(xyz.zip(%w[x y z].map{|k|declared[k]}).sum{|a,b|(a-b)**2});a=Math.atan2(Math.sin(yaw-declared['yaw']),Math.cos(yaw-declared['yaw'])).abs
  raise 'Actual fixture placement outside original tolerance' unless d<=f.fetch('plan').fetch('placement_tolerance_m')&&a<=f.fetch('plan').fetch('yaw_tolerance_rad')
  raise 'Temporary obstacle still present' if rows.any?{|x|x['name']=='Validation temporary transit barrier'}
  raise 'Mixed/pair validation fixture still in actual snapshot' unless rows.none?{|x|x['name'].start_with?('e7_')&&x['name']!=NAME}
  true
 end
end
