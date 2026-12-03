plan_path, snapshot_path = ARGV
plan = JSON.parse(File.read(plan_path))
poses = JSON.parse(File.read(snapshot_path)).fetch('pose').to_h { |pose| [pose.fetch('name', ''), pose] }
errors = []
plan.fetch('expected_absent').each { |name| errors << "still present: #{name}" if poses.key?(name) }
(plan.fetch('expected_added') + plan.fetch('expected_defaults')).each do |expected|
  actual = poses[expected.fetch('model')]
  if actual.nil?
    errors << "absent: #{expected['model']}"
    next
  end
  if expected.key?('native_id') && actual.fetch('id').to_s != expected.fetch('native_id').to_s
    errors << "Original default native ID changed: #{expected['model']}"
  end
  p = actual.fetch('position', {})
  q = actual.fetch('orientation', {})
  xyz = %w[x y z].map { |axis| Float(p.fetch(axis, 0.0)) }
  desired = %w[x y z].map { |axis| Float(expected.fetch(axis)) }
  position_error = Math.sqrt(3.times.sum { |i| (xyz[i] - desired[i])**2 })
  x, y, z, w = %w[x y z w].map { |axis| Float(q.fetch(axis, axis == 'w' ? 1.0 : 0.0)) }
  yaw = Math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
  yaw_error = Math.atan2(Math.sin(yaw - expected.fetch('yaw')), Math.cos(yaw - expected.fetch('yaw'))).abs
  errors << "placement error #{expected['model']}: #{position_error}m, #{yaw_error}rad" unless
    position_error.finite? && yaw_error.finite? && position_error <= plan.fetch('placement_tolerance_m') &&
    yaw_error <= plan.fetch('yaw_tolerance_rad')
end
unless errors.empty?
  warn errors.join("\n")
  exit 1
end
