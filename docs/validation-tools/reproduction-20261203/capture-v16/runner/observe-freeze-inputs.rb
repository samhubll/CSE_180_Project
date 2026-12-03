# Read-only hash observation, not approval and not a ready freeze.
require 'digest'
require 'json'
abort 'Usage: observe-freeze-inputs.rb ACTUAL_ABSOLUTE_CURRENT_WORLD_REVIEW_DIRECTORY' unless
  ARGV.size == 1 && ARGV.first.start_with?('/') && File.directory?(ARGV.first)
paths = JSON.parse(File.read(File.join(__dir__, 'freeze-input-paths.json')))
names = %w[source-identity.txt startup-complete.json startup-log-excerpt.txt actual-robot-description.urdf actual-robot-description-check.json]
missing = []
sha = lambda do |path|
  if File.file?(path); Digest::SHA256.file(path).hexdigest
  else; missing << path; 'MISSING_NOT_APPROVED'; end
end
puts JSON.pretty_generate({observations_only: true, root_review_flags_set: false,
  readiness_or_PASS_claimed: false, artifact_sha256: paths.transform_values { |p| sha.call(p) },
  current_world_review_directory: ARGV.first,
  review_file_sha256: names.to_h { |n| [n, sha.call(File.join(ARGV.first,n))] }, missing_files: missing})
