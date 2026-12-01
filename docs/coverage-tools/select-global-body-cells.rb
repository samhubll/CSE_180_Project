#!/usr/bin/env ruby
# Offline only: join source-body certificates to the retained global cell set.
require 'csv'
require 'json'
require 'set'
require 'fileutils'
abort 'select-global-body-cells.rb UNPROVED.csv BODY_DIR OUTDIR' unless ARGV.size == 3
unproved, body_dir, out = ARGV
FileUtils.mkdir_p(out)
key = ->(row) { [Float(row[0]).round(8), Float(row[1]).round(8)] }
remaining = CSV.read(unproved, headers: true).map { |row| key.call(row) }.to_set
selected = {}
%w[MaleVisitorOnPhone casual_female].each do |name|
  rows = CSV.read(File.join(body_dir, "#{name}.csv"), headers: true)
  selected[name] = rows.select do |row|
    row['internal'] == '1' && row['all_yaws_proven_collision'] == '0' &&
      remaining.include?(key.call(row))
  end.map { |row| key.call(row) }.to_set
end
union = selected.values.reduce(Set.new, :|)
# Preserve original unproved-file order and floating representations.
CSV.open(File.join(out, 'targets.csv'), 'w') do |csv|
  csv << %w[x y]
  CSV.foreach(unproved, headers: true) do |row|
    csv << [row[0], row[1]] if union.include?(key.call(row))
  end
end
summary = {
  scope: 'Internal cells not excluded by either source-body whole-cell all-yaw proof',
  remaining_by_body: selected.transform_values(&:size), union_cells: union.size,
  not_excluded_is_not_free_placement_proof: true,
  full_coverage: false, E7_pass_claimed: false
}
File.write(File.join(out, 'selection.json'), JSON.pretty_generate(summary) + "\n")
puts JSON.pretty_generate(summary)
