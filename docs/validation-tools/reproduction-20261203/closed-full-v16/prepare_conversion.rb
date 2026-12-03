# Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
# Writes only a NEW offline conversion directory after closed guards.
require_relative 'closed_guards'
abort 'Usage prepare_conversion.rb CLOSED_RUN NEW_ABSOLUTE_CONVERSION_DIRECTORY' unless ARGV.size==2
run,out=ARGV.map{|x|File.expand_path(x)};e7_closed!(run);raise 'Output exists' if File.exist?(out)
m=YAML.safe_load(File.read(run+'/raw-bag/metadata.yaml')).fetch('rosbag2_bagfile_information')
raise 'Wrong compression' unless m['compression_mode'].to_s.upcase=='FILE'&&m['compression_format']=='zstd'
parts=m.fetch('relative_file_paths');raise 'Missing compressed chunks' if parts.empty?
parts.each{|p|raise 'Unsafe chunk path' unless File.basename(p)==p&&p.end_with?('.db3.zstd')&&File.file?(run+'/raw-bag/'+p)}
FileUtils.mkdir_p(out+'/input-copy');FileUtils.cp(run+'/raw-bag/metadata.yaml',out+'/input-copy/metadata.yaml')
parts.each{|p|FileUtils.cp(run+'/raw-bag/'+p,out+'/input-copy/'+p)}
proof={scope:'Closed canonical compressed bytes preserved before OFFLINE conversion; no conversion/live/mission PASS yet',canonical:[e7_pin(run+'/raw-bag/metadata.yaml')]+parts.map{|p|e7_pin(run+'/raw-bag/'+p)},copied_parts:parts.map{|p|e7_pin(out+'/input-copy/'+p)}}
File.write(out+'/input-manifest.json',JSON.pretty_generate(proof)+"\n")
File.write(out+'/convert.yaml',YAML.dump({'output_bags'=>[{'uri'=>out+'/uncompressed','storage_id'=>'sqlite3','all_topics'=>true,'compression_mode'=>'','compression_format'=>'','max_bagfile_size'=>1073741824,'max_bagfile_duration'=>900}]}))
puts "Prepared #{out}; run only the documented OFFLINE rosbag convert, save convert.exit, then analyze."
