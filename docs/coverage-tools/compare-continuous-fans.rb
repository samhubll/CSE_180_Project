#!/usr/bin/env ruby
# Offline map-cell certificates only. No person truth or runtime interfaces.
require 'csv'
require 'json'
require 'set'
require 'fileutils'
abort 'compare-continuous-fans.rb MAP OLD.csv NEW.csv BODY_DIR OUTDIR' unless ARGV.size == 5
map, old_path, new_path, body_dir, out_dir = ARGV
FileUtils.mkdir_p(out_dir)
key = ->(row) { [Float(row[0]).round(8), Float(row[1]).round(8)] }
old_set = CSV.read(old_path, headers: true).map { |r| key.call(r) }.to_set
new_set = CSV.read(new_path, headers: true).map { |r| key.call(r) }.to_set
{ 'losses' => new_set - old_set, 'gains' => old_set - new_set }.each do |name, points|
  CSV.open(File.join(out_dir, "continuous-#{name}.csv"), 'w') do |csv|
    csv << %w[x_m y_m]
    points.sort.each { |point| csv << point }
  end
end
# First invocation can prepare loss targets before the independent body run.
exit 0 unless File.file?(File.join(body_dir, 'MaleVisitorOnPhone.csv'))
bytes = File.binread(map)
pos = 0
tokens = []
while tokens.size < 4
  pos += 1 while bytes.getbyte(pos) && bytes.getbyte(pos) <= 32
  if bytes.getbyte(pos) == 35
    pos = bytes.index("\n", pos) + 1
    next
  end
  endpos = pos
  endpos += 1 while bytes.getbyte(endpos) && bytes.getbyte(endpos) > 32
  tokens << bytes[pos...endpos]
  pos = endpos
end
abort 'Unexpected fixed map format' unless tokens == %w[P5 1006 1674 255]
pos += 1
width, height = 1006, 1674
pixels = bytes.byteslice(pos, width * height)
abort 'Truncated map' unless pixels.size == width * height
bodies = %w[MaleVisitorOnPhone casual_female].to_h do |name|
  rows = CSV.read(File.join(body_dir, "#{name}.csv"), headers: true)
  [name, rows.to_h { |r| [key.call(r), r['all_yaws_proven_collision'] == '1'] }]
end
clearances = []
CSV.open(File.join(out_dir, 'continuous-loss-details.csv'), 'w') do |out|
  out << %w[x_m y_m exact_map_clearance_m prism_entire_cell_all_yaw_collision_proven box_entire_cell_all_yaw_collision_proven]
  (new_set - old_set).sort.each do |x, y|
    col = ((x + 15.1) / 0.03).floor
    row = height - 1 - ((y + 25) / 0.03).floor
    best = [x + 15.1, -15.1 + width * 0.03 - x, y + 25, -25 + height * 0.03 - y].min
    radius = 30
    loop do
      (-radius..radius).each do |dy|
        (-radius..radius).each do |dx|
          bx, by = col + dx, row + dy
          next if bx < 0 || by < 0 || bx >= width || by >= height || pixels.getbyte(by * width + bx) > 229
          tx, ty = -15.1 + (bx + 0.5) * 0.03, -25 + (height - by - 0.5) * 0.03
          distance = Math.hypot([0, (x - tx).abs - 0.015].max, [0, (y - ty).abs - 0.015].max)
          best = [best, distance].min
        end
      end
      # Any omitted cell rectangle is farther than this bound.
      break if best < radius * 0.03 - 0.03 || radius >= [width, height].max
      radius *= 2
    end
    clearances << best
    k = [x.round(8), y.round(8)]
    out << [x, y, best, bodies.fetch('MaleVisitorOnPhone').fetch(k), bodies.fetch('casual_female').fetch(k)]
  end
end
puts JSON.pretty_generate({ lost: (new_set - old_set).size, gained: (old_set - new_set).size,
                            exact_map_clearance_bounds_m: clearances.minmax,
                            all_lost_centers_below_robot_component_clearance: clearances.all? { |d| d < 0.45 } })
