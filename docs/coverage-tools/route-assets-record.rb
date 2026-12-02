#!/usr/bin/env ruby
# Offline route-artifact postprocessing only. No ROS, simulator or person input.
require 'json'
require 'csv'
require 'digest'
require 'fileutils'
require 'cgi'
require 'set'
abort 'Usage: route-assets-record.rb COMPLETED_RUN_DIRECTORY [MAP.pgm] [BASELINE_SUFFIX]' unless (1..3).cover?(ARGV.size)
root=File.expand_path('../..',__dir__)
run=File.expand_path(ARGV[0]);map=ARGV[1]||'/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
asset=File.join(root,'docs/assets')
baseline_suffix=ARGV[2]||'baseline73-broad'
abort 'Invalid baseline suffix' unless baseline_suffix.match?(/\Abaseline[0-9]+[a-z0-9-]*\z/)
baseline_path=->(name){File.join(asset,name.sub(/(\.[^.]+)\z/,"-#{baseline_suffix}\\1"))}
hash_file=->(path){Digest::SHA256.file(path).hexdigest}
read=->(path){JSON.parse(File.read(path))}
inputs=%w[search/include/search/coverage_plan.hpp search/test/coverage_map.cpp docs/coverage-tools/route-details.cpp docs/coverage-tools/route-assets-record.rb].to_h{|p|[p,hash_file.call(File.join(root,p))]}
expected=read.call(File.join(run,'coverage-inputs.json'))
expected.each{|path,sha|abort "Input changed since compilation: #{path}" unless inputs[path]==sha}
header_sha=inputs.fetch('search/include/search/coverage_plan.hpp')
source={coverage_input_sha256:inputs,map_sha256:hash_file.call(map)}
coarse=read.call(File.join(run,'coarse-metrics.json'));native=read.call(File.join(run,'native-metrics.json'))
details=read.call(File.join(run,'details/details.json'))
raise 'Inconsistent route counts' unless [coarse['waypoints'],native['waypoints'],details['waypoints']].uniq.size==1
route_count=native.fetch('waypoints')
archive_name="coverage-archive-#{baseline_suffix}.json"
archive=read.call(File.join(asset,archive_name))
archive.fetch('artifacts').each do |entry|
 raise "Historical archive changed: #{entry.fetch('historical_path')}" unless hash_file.call(File.join(root,entry.fetch('historical_path')))==entry.fetch('sha256')
end
old_waypoints=CSV.read(baseline_path.call('coverage-waypoints.csv'),headers:true)
new_waypoints=CSV.read(File.join(run,'coverage-waypoints.csv'),headers:true)
same_waypoint=->(left,right){%w[x_m y_m first_yaw_rad position_tolerance_m].all?{|key|(Float(left.fetch(key))-Float(right.fetch(key))).abs<1e-8}}
retained=old_waypoints.count{|old|new_waypoints.any?{|current|same_waypoint.call(old,current)}}
added=new_waypoints.reject{|current|old_waypoints.any?{|old|same_waypoint.call(old,current)}}
{
 'coverage-waypoints.csv'=>'coverage-waypoints.csv','coverage-gaps.csv'=>'coverage-gaps.csv',
 'coverage-fine-waypoints.csv'=>'coverage-fine-waypoints.csv','coverage-fine-gaps.csv'=>'coverage-fine-gaps.csv',
 'details/goal-disks.csv'=>'coverage-goal-disks.csv',
 'details/route-legs.csv'=>'coverage-route-legs.csv'
}.each{|from,to|FileUtils.cp(File.join(run,from),File.join(asset,to))}
[['coverage-coarse-metrics.json',coarse],['coverage-metrics.json',native],['coverage-route-details.json',details]].each do |name,value|
 File.write(File.join(asset,name),JSON.pretty_generate(value.merge(source))+"\n")
end
svg=File.read(File.join(run,'coverage-plan.svg'))
svg=svg.sub(/(<svg[^>]*>)/, '\\1'+"\n<metadata id=\"coverage-input-provenance\">#{CGI.escapeHTML(JSON.generate(source))}</metadata>")
File.write(File.join(asset,'coverage-plan.svg'),svg)
raise 'SVG render failed' unless system('rsvg-convert',File.join(asset,'coverage-plan.svg'),'-o',File.join(asset,'coverage-plan.png'))
# Preserve previous numerical comparison rows with an explicit historical label.
previous=baseline_path.call('coverage-comparison.csv')
comparison=CSV.read(previous,headers:true);rows=comparison.map(&:to_h)
rows.each do |row|
 label=row.fetch('plan')
 row['plan']=label.sub(/\Abroad73_/, 'baseline73_broad_') if label.start_with?('broad73_')
 row['plan']=label.sub(/\Afinal_/, 'baseline73_shelfedge_xy03_') if label.start_with?('final_minimum2_7_axial2_611_route73')
end
[[coarse,"route#{route_count}_minimum2_7_axial2_611"],[native,"route#{route_count}_minimum2_7_axial2_611_native"]].each do |metrics,label|
 all=metrics.fetch('all_known_free');safe=metrics.fetch('reachable_safe')
 groups={'all_known_free'=>all,'reachable_safe'=>safe,'edge_or_disconnected'=>{'visible'=>all['visible']-safe['visible'],'total'=>all['total']-safe['total'],'gap_area_m2'=>all['gap_area_m2']-safe['gap_area_m2']}}
 groups.each do |name,group|
  rows<<{'plan'=>label,'min_range_m'=>metrics['minimum_range_m'],'max_range_m'=>metrics['maximum_range_m'],'waypoints'=>metrics['waypoints'],'sample_spacing_m'=>metrics['sample_spacing_m'],'target_set'=>name,'visible_samples'=>group['visible'],'total_samples'=>group['total'],'visibility_percent'=>format('%.6f',100.0*group['visible']/group['total']),'gap_area_m2'=>format('%.4f',group['gap_area_m2']),'min_goal_clearance_m'=>details['minimum_conservative_nominal_m'],'minimum_optical_depth_m'=>metrics['minimum_optical_depth_m']}
 end
end
CSV.open(File.join(asset,'coverage-comparison.csv'),'w'){|csv|csv<<comparison.headers;rows.each{|row|csv<<comparison.headers.map{|key|row[key]}}}
gap_set=->(path){CSV.read(path,headers:true).map{|row|[row.fetch('target_x_m'),row.fetch('target_y_m')]}.to_set}
old_gaps=gap_set.call(baseline_path.call('coverage-fine-gaps.csv'));new_gaps=gap_set.call(File.join(asset,'coverage-fine-gaps.csv'))
coarse_identical=File.binread(File.join(asset,'coverage-gaps.csv'))==File.binread(baseline_path.call('coverage-gaps.csv'))
limits=[0,0.05,0.10,0.15,0.20,0.22,0.25,0.30,0.35,0.40,0.45,10]
CSV.open(File.join(asset,'coverage-gap-clearance-histogram.csv'),'w') do |csv|
 csv<<%w[target_grid_m clearance_method clearance_low_inclusive_m clearance_high_exclusive_m gap_cells]
 [[0.15,'coverage-gaps.csv'],[0.03,'coverage-fine-gaps.csv']].each do |spacing,name|
  gaps=CSV.read(File.join(asset,name),headers:true)
  %w[conservative_target_clearance_m exact_target_clearance_m].each do |method|
   limits.each_cons(2){|low,high|csv<<[spacing,method,low,high,gaps.count{|row|Float(row.fetch(method))>=low&&Float(row.fetch(method))<high}]}
  end
 end
end
native_gap_rows=CSV.read(File.join(asset,'coverage-fine-gaps.csv'),headers:true)
maximum_exact_gap_clearance=native_gap_rows.map{|row|Float(row.fetch('exact_target_clearance_m'))}.max
pool=CSV.read(baseline_path.call('coverage-refinement-pool.csv'),headers:true)
stop_column="final#{route_count}_stop";gate_column="final#{route_count}_position_tolerance_m"
pool_headers=(pool.headers+[stop_column,gate_column,'purpose']).uniq;pool_rows=pool.map(&:to_h)
pool_rows.each{|row|row[stop_column]=nil;row[gate_column]=nil}
CSV.read(File.join(asset,'coverage-waypoints.csv'),headers:true).each do |waypoint|
 matches=pool_rows.select{|row|Math.hypot(Float(row.fetch('x_m'))-Float(waypoint.fetch('x_m')),Float(row.fetch('y_m'))-Float(waypoint.fetch('y_m')))<1e-8&&(Float(row.fetch('first_yaw_rad'))-Float(waypoint.fetch('first_yaw_rad'))).remainder(2*Math::PI).abs<1e-8}
 raise 'Ambiguous pool candidate' if matches.size>1
 if matches.empty?
  candidate={'pool_index'=>pool_rows.map{|row|Integer(row.fetch('pool_index'))}.max+1,
   'source'=>"map_geometry_route#{route_count}_viewpoint",'x_m'=>waypoint['x_m'],'y_m'=>waypoint['y_m'],
   'first_yaw_rad'=>waypoint['first_yaw_rad'],'position_tolerance_m'=>waypoint['position_tolerance_m'],
   'conservative_goal_clearance_m'=>waypoint['conservative_goal_clearance_m'],
   'minimum_range_m'=>native['minimum_range_m'],'minimum_optical_depth_m'=>native['minimum_optical_depth_m'],
   'purpose'=>'Additional ordinary-gate viewpoint selected from warehouse occupancy-map geometry and accepted-disk clearance; no person-position selection.'}
  pool_rows<<candidate;matches=[candidate]
 end
 matches.first[stop_column]=waypoint['waypoint'];matches.first[gate_column]=waypoint['position_tolerance_m']
end
CSV.open(File.join(asset,'coverage-refinement-pool.csv'),'w'){|csv|csv<<pool_headers;pool_rows.each{|row|csv<<pool_headers.map{|key|row[key]}}}
validation=[
 "Offline route#{route_count} route-asset regeneration; no ROS, simulator or person-position inputs.",
 "Coverage header SHA256: #{header_sha}","Map SHA256: #{source[:map_sha256]}",
 "Route: #{native['waypoints']} stops / #{native['waypoints']*8} planned views; nominal goals passed the map check.",
 "Coarse: #{coarse['all_known_free']['visible']}/#{coarse['all_known_free']['total']} known-free; #{coarse['reachable_safe']['visible']}/#{coarse['reachable_safe']['total']} safe; gap area #{coarse['all_known_free']['gap_area_m2']} m2.",
 "Native: #{native['all_known_free']['visible']}/#{native['all_known_free']['total']} known-free; #{native['reachable_safe']['visible']}/#{native['reachable_safe']['total']} safe; #{new_gaps.size} gaps, #{native['all_known_free']['gap_area_m2']} m2.",
 "Versus #{baseline_suffix}: #{retained}/#{old_waypoints.size} previous viewpoints retained; #{added.size} added viewpoint(s); #{(old_gaps-new_gaps).size} gained and #{(new_gaps-old_gaps).size} lost native target centers.",
 "Maximum exact native-gap clearance: #{maximum_exact_gap_clearance} m. This does not prove a gap unoccupiable.",
 "Coarse gap bytes unchanged from #{baseline_suffix}: #{coarse_identical}.",
 "Grid travel: #{details['four_connected_travel_before_return_m']} m before offline seed return + #{details['nominal_seed_return_m']} m return = #{details['total_nominal_grid_travel_m']} m.",
 'Index zero in route-legs.csv is the offline ordering seed; production records actual home. Grid distances omit within-cell connector lengths and turning costs.',
 "Arrival gates: #{details['tight_0_05']} at 0.05 m, #{details['critical_0_03']} at 0.03 m, #{details['ordinary_0_25']} at 0.25 m.",
 'Current map, route CSVs, residuals, histogram, goal disks, route legs and comparison are pinned by coverage-route-assets-reproduction.json.',
 "Historical artifact bytes remain pinned by #{archive_name}; earlier baseline archives retain their own provenance limitations.",
 'Fixed/common/global/body audits are separate. These nominal finite map figures do not prove complete coverage, recognition, localization, executed travel/scans or return home.',
 'full_coverage remains false; actual_execution_verified remains false.'
]
File.write(File.join(asset,'coverage-validation.txt'),validation.join("\n")+"\n")
artifact_names=%w[coverage-plan.svg coverage-plan.png coverage-metrics.json coverage-coarse-metrics.json coverage-route-details.json coverage-route-legs.csv coverage-gap-clearance-histogram.csv coverage-refinement-pool.csv coverage-validation.txt coverage-gaps.csv coverage-fine-gaps.csv coverage-waypoints.csv coverage-fine-waypoints.csv coverage-goal-disks.csv coverage-comparison.csv]
record={kind:"offline_route#{route_count}_route_asset_reproduction",source:source,route_waypoints:route_count,views:route_count*8,nominal_coarse:coarse,nominal_native:native,route_details:details,previous_route_waypoints:old_waypoints.size,retained_previous_waypoints:retained,added_waypoints:added.map(&:to_h),native_targets_gained_over_previous_route:(old_gaps-new_gaps).size,native_targets_lost_over_previous_route:(new_gaps-old_gaps).size,coarse_gaps_byte_identical_to_previous_route:coarse_identical,maximum_native_gap_exact_clearance_m:maximum_exact_gap_clearance,artifact_sha256:artifact_names.to_h{|name|[name,hash_file.call(File.join(asset,name))]},historical_archive:archive_name,historical_header_sha256:archive.fetch('header_sha256'),full_coverage:false,actual_execution_verified:false,ros_or_simulator_used:false,person_positions_used:false,rendered_png:true,png_visually_inspected:false,scope:'Nominal finite occupancy-map targets and four-connected grid travel only; fixed/common/global/body audits and actual camera/mission acceptance are separate.',commands:[
 'g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include search/test/coverage_map.cpp -o RUN/coverage_map',
 'g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include docs/coverage-tools/route-details.cpp -o RUN/route_details',
 'RUN/coverage_map MAP.pgm 8 --check RUN/coverage-plan.svg 5 RUN/coverage RUN/coarse-metrics.json > RUN/coarse.log',
 'RUN/coverage_map MAP.pgm 8 --check RUN/native.svg 1 RUN/coverage-fine RUN/native-metrics.json > RUN/native.log',
 'RUN/route_details MAP.pgm RUN/details > RUN/details.log',
 "ruby docs/coverage-tools/route-assets-record.rb RUN MAP.pgm #{baseline_suffix}"
],reproduction_note:'Before compilation save JSON mapping the header, coverage_map.cpp, route-details.cpp and route-assets-record.rb to their SHA256 under RUN/coverage-inputs.json; create RUN/details. RUN denotes one fresh output directory. CSV source identity is pinned by this artifact-hash record; SVG embeds its input hashes. BASELINE_SUFFIX selects an existing exact-byte historical archive; the default is baseline73-broad.'}
File.write(File.join(asset,'coverage-route-assets-reproduction.json'),JSON.pretty_generate(record)+"\n")
puts JSON.pretty_generate(record.reject{|key,_|%i[commands artifact_sha256 source].include?(key)})
