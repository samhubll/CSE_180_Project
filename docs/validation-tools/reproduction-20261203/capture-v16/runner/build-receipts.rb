# Actual saved build/tests plus root's new same-source readers; no fake driver rc.
def reviewed_build_identity!(freeze)
  raise 'Wrong explicit current build receipt layout' unless
    freeze['build_receipt_mode'] == 'actual_same_source_saved_build_tests_plus_new_readers'
  path=freeze.fetch('build_run');raise 'Absolute actual current receipt view required' unless
    path.is_a?(String)&&path.start_with?('/')&&File.directory?(path)
  pins=freeze.fetch('build_receipt_files');raise 'Actual build receipt pins missing' unless pins.is_a?(Array)&&!pins.empty?
  pins.each do |row|
    p=row.fetch('path');raise 'Actual build receipt changed or missing' unless
      p.start_with?('/')&&File.file?(p)&&row['sha256'].is_a?(String)&&checksum(p)==row['sha256']
  end
  derivation=read_json(path+'/derivation.json');identity=derivation.fetch('source_identity')
  raise 'Build source differs from current candidate' unless identity==freeze['production_identity']&&identity.match?(/\A[0-9a-f]{64}\z/)
  codes=read_json(path+'/command-results.json')
  raise 'Actual current build/env/tests/readers/resources not all zero' unless
    %w[build env test search detector install].all?{|k|codes[k]==0}&&codes['source_identity_unchanged']==true
  originals=%w[saved_build_receipt saved_tests_receipt].map{|k|derivation.fetch(k)}
  raise 'Actual original build or test exit not zero' unless originals.all?{|p|File.read(p).strip=='0'&&pins.any?{|r|r['path']==p}}
  derivation.fetch('copied_logs').each do|name,original|
    raise 'Saved build/test log was rewritten' unless checksum(path+'/'+name)==checksum(original)
  end
  source_pin=pins.find{|r|File.basename(r['path'])=='candidate-source-identity.txt'}
  raise 'Actual candidate source marker missing' unless source_pin&&File.read(source_pin['path']).strip==identity
  raise 'Current Search result summary missing' unless File.read(path+'/search-tests.log').include?('Summary: 218 tests, 0 errors, 0 failures, 0 skipped')
  raise 'Current detector result summary missing' unless File.read(path+'/detector-tests.log').include?('Summary: 3 tests, 0 errors, 0 failures, 1 skipped')
  [path,identity]
end
