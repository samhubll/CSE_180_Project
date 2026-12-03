# Pure closed-file bindings. No live ROS, process signals or SQLite.
require 'json';require 'digest'
def read_json(path);JSON.parse(File.read(path));end
def checksum(path);Digest::SHA256.file(path).hexdigest;end
def artifact(path);{path:path,sha256:checksum(path),bytes:File.size(path)};end
module IndependentFullDefault
 def self.pin!(row)
  raise 'Missing actual independent full-default evidence pin' unless row.is_a?(Hash)&&row['path'].is_a?(String)&&row['path'].start_with?('/')&&File.file?(row['path'])&&row['sha256'].is_a?(String)&&row['sha256'].match?(/\A[0-9a-f]{64}\z/)&&Digest::SHA256.file(row['path']).hexdigest==row['sha256']
  row['path']
 end
end
require_relative 'qualification-guards'
def current_two_qualifiers!
 binding=read_json(File.join(__dir__,'qualifications.json'));cid='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
 reviewed_qualification_binding!(binding,cid,binding.fetch('completed_smoke_native_accuracy_receipt').fetch('actual_qualification_runs').map{|r|r.fetch('mission')})
end
puts JSON.pretty_generate(current_two_qualifiers!) if $PROGRAM_NAME==__FILE__
