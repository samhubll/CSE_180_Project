#!/usr/bin/env ruby
# Pure mocks: evaluates only the actual verify-process branch. No /proc reads,
# signals, complete helper/runner sourcing, ROS, fixture or simulation calls.
require 'json';require 'digest';require 'stringio'
body=File.read(File.join(__dir__,'verify-process-body.rb'))
if ARGV[0]
 full=File.read(ARGV[0]);actual=full.match(/when 'verify-process'\n(.*?)\nwhen 'state'/m)[1]+"\n"
 raise 'Actual helper branch differs from tracked regression body' unless actual==body
 body=actual
end
$body=body
$normal_row={pid:12345,start_ticks:'100',state:'S',argv:['/mock/relay']}
$normal_expected={'pid'=>12345,'start_ticks'=>'100'}
def process_row(_argument);$row;end
def read_json(_path);$expected;end
class << File
 def realpath(path)
  $realpath_calls<<path
  raise Errno::ENOENT,path unless $paths.key?(path)
  $paths[path]
 end
end
class << Digest::SHA256
 def file(path)
  $hash_calls<<path
  raise Errno::ENOENT,path unless $hashes.key?(path)
  Struct.new(:hexdigest).new($hashes[path])
 end
end
def evaluate(source,changes={})
 $row=Marshal.load(Marshal.dump($normal_row)).merge(changes.fetch(:row,{}))
 $expected=$normal_expected.merge(changes.fetch(:expected,{}))
 $paths={'/mock/relay'=>'/mock/relay','/proc/12345/exe'=>'/mock/relay'}.merge(changes.fetch(:paths,{}))
 changes.fetch(:missing_paths,[]).each{|path|$paths.delete(path)}
 $hashes={'/proc/12345/exe'=>'11'*32}.merge(changes.fetch(:hashes,{}));$realpath_calls=[];$hash_calls=[]
 ENV['CSE180_F3_RELAY_EXECUTABLE']='/mock/relay';ENV['CSE180_F3_RELAY_SHA256']='11'*32
 ARGV.replace(['12345','mock-token.json','depth']);old_stderr=$stderr;$stderr=StringIO.new
 begin
  eval(source,binding,'actual-verify-process-branch.rb');{accepted:true}
 rescue SystemExit,StandardError=>e
  {accepted:false,error_class:e.class.name,message:e.message}
 ensure
  $stderr=old_stderr
 end
end
results=[]
def check(results,name,condition)
 raise 'FAILED '+name unless condition
 results<<{name:name,passed:true}
end
old=$body.gsub('#{p.fetch(:pid)}','#{pid}');r=evaluate(old)
check(results,'historical adapted branch reproduces undefinedpid NameError',!r[:accepted]&&r[:error_class]=='NameError'&&r[:message].include?('pid'))
r=evaluate($body);check(results,'matching owned token argv executable and hash accepted',r[:accepted]&&$realpath_calls.include?('/proc/12345/exe')&&$hash_calls==['/proc/12345/exe'])
r=evaluate($body,row:{pid:12346});check(results,'wrong PID rejected before executable query',!r[:accepted]&&$realpath_calls.empty?&&$hash_calls.empty?)
r=evaluate($body,row:{start_ticks:'101'});check(results,'reused PID start token rejected',!r[:accepted]&&$realpath_calls.empty?)
r=evaluate($body,row:{state:'Z'});check(results,'zombie rejected',!r[:accepted]&&$realpath_calls.empty?)
r=evaluate($body,row:{argv:['/unowned']},paths:{'/unowned'=>'/unowned'});check(results,'wrong argv executable rejected',!r[:accepted]&&$hash_calls.empty?)
r=evaluate($body,paths:{'/proc/12345/exe'=>'/replaced/relay'});check(results,'changed actual proc executable rejected',!r[:accepted]&&$hash_calls.empty?)
r=evaluate($body,hashes:{'/proc/12345/exe'=>'22'*32});check(results,'changed actual executable hash rejected',!r[:accepted]&&$hash_calls==['/proc/12345/exe'])
r=evaluate($body,missing_paths:['/proc/12345/exe']);check(results,'vanished executable fails closed',!r[:accepted]&&$hash_calls.empty?)
puts JSON.pretty_generate({scope:'Pure mocked actual verify-process branch; no real process/ROS calls',branch_sha256:Digest::SHA256.hexdigest(body),checks_passed:results.size,checks:results})
