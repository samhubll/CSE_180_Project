# Copyright 2026 CSE180 student
# SPDX-License-Identifier: Apache-2.0
# Offline-only shell/path/refusal tests. Mock environment exits before ROS.
require 'json'
require 'digest'
require 'tmpdir'
require 'fileutils'
require 'open3'
require 'shellwords'
abort 'Usage: ruby test-runner.rb REVIEWED_GUARDED_BINARY' unless ARGV.size==1
binary=File.expand_path(ARGV.fetch(0));tool=File.expand_path(__dir__)
cap_text,cap_err,cap_status=Open3.capture3(binary,'--capabilities')
cap=JSON.parse(cap_text)
abort 'Expected exact-source pre-ROS guard' unless cap_status.success?&&cap['ROS_initialized']==false&&cap['guard']=='confirmed_prerequisite_guard_v1'&&cap['source_sha256']==Digest::SHA256.file(tool+'/tf_epoch_fault_guarded.cpp').hexdigest
root=Dir.mktmpdir('cse180-f6-portable-offline-')
results=[]
runner=tool+'/run-case.sh';text=File.read(runner)
text.scan(/<<'RUBY'\n(.*?)\nRUBY/m).flatten.each_with_index do |block,i|
  path=root+"/embedded-#{i}.rb";File.write(path,block+"\n")
  _,_,status=Open3.capture3('ruby','-c',path)
  results<<{case:"embedded_ruby_#{i}",passed:status.success?}
end
abort 'Expected five embedded Ruby blocks' unless results.size==5
_,_,status=Open3.capture3('bash','-n',runner)
results<<{case:'bash_syntax',passed:status.success?}
marker=root+'/legacy-was-executed'
legacy=root+'/legacy-relay';File.write(legacy,"#!/bin/sh\nprintf 'unexpected' > #{Shellwords.escape(marker)}\nexit 99\n");File.chmod(0700,legacy)
args=['--acknowledge-visible-positive-gazebo-case',root+'/must-not-be-created',root+'/unused-owner','17',legacy,'/usr/bin/true','/usr/bin/true','/usr/bin/true']
stdout,stderr,status=Open3.capture3('bash',runner,*args)
File.write(root+'/old-refusal.stdout',stdout);File.write(root+'/old-refusal.stderr',stderr)
results<<{case:'old_binary_refused_before_environment_and_output',exit:status.exitstatus,passed:status.exitstatus==2&&!File.exist?(marker)&&!File.exist?(args[1])}
# Copy only the tool into a deliberately relocated mock repository. Its shell
# environment records access then exits93; no ROS setup/binary can run.
repo=root+'/relocated workspace/src/student repository'
relocated=repo+'/docs/validation-tools/f6-epoch'
FileUtils.mkdir_p(File.dirname(relocated));FileUtils.cp_r(tool,relocated)
FileUtils.mkdir_p(repo+'/scripts')
environment_marker=root+'/mock-environment-accessed'
File.write(repo+'/scripts/ros-env.bash',"printf '%s\\n' \"${CSE180_F6_OPTIONAL_UNSET}\" > #{Shellwords.escape(environment_marker)}\nreturn 93\n")
args[1]=root+'/relocated-case';args[4]=binary
stdout,stderr,status=Open3.capture3({'CSE180_F6_OPTIONAL_UNSET'=>nil},'bash',relocated+'/run-case.sh',*args)
File.write(root+'/relocated.stdout',stdout);File.write(root+'/relocated.stderr',stderr)
results<<{case:'relocated_path_with_spaces_and_optional_unset_environment',exit:status.exitstatus,passed:status.exitstatus==93&&File.file?(environment_marker)&&!File.exist?(args[1])}
File.delete(environment_marker)
args[4]=legacy
_,_,status=Open3.capture3('bash',relocated+'/run-case.sh',*args)
results<<{case:'relocated_old_binary_refused_before_mock_environment',exit:status.exitstatus,passed:status.exitstatus==2&&!File.exist?(environment_marker)&&!File.exist?(marker)&&!File.exist?(args[1])}
report={scope:'OFFLINE ONLY: mock environment/refusal tests, no ROS/Gazebo initialization or motion',passed:results.all?{|r|r[:passed]},checks:results.size,results:results,capabilities:cap,binary_sha256:Digest::SHA256.file(binary).hexdigest,tool_files:Dir.glob(tool+'/*').select{|p|File.file?(p)}.map{|p|{path:p,sha256:Digest::SHA256.file(p).hexdigest}}}
File.write(root+'/results.json',JSON.pretty_generate(report)+"\n")
puts JSON.generate(report.slice(:scope,:passed,:checks).merge(results:root+'/results.json'))
exit(report[:passed] ? 0 : 1)
