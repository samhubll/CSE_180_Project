# Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
require 'json';require 'digest'
b=File.dirname(__FILE__);m=JSON.parse(File.read(b+'/manifest.json'));m.fetch('files').each do |f|
 raise 'Frozen adapter dependency changed: '+f.fetch('path') unless File.file?(f.fetch('path')) && File.size(f['path'])==f.fetch('bytes') && Digest::SHA256.file(f['path']).hexdigest==f.fetch('sha256')
end
puts JSON.generate({frozen_dependencies_verified:m.fetch('files').size,offline_only:true,live_evidence:false})
