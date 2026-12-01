#!/usr/bin/env ruby
# Offline route-artifact postprocessing only. No ROS, simulator or person input.
require 'json'
require 'csv'
require 'digest'
require 'fileutils'
require 'cgi'
require 'set'
abort 'Usage: route-assets-record.rb COMPLETED_RUN_DIRECTORY [MAP.pgm]' unless (1..2).cover?(ARGV.size)
root=File.expand_path('../..',__dir__)
run=File.expand_path(ARGV[0]);map=ARGV[1]||'/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
asset=File.join(root,'docs/assets')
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
previous=File.join(asset,'coverage-comparison-baseline73-shelfedge-xy03.csv')
comparison=CSV.read(previous,headers:true);rows=comparison.map(&:to_h)
rows.each{|r|r['plan']=r['plan'].sub('final_minimum2_7_axial2_611_route73','baseline73_shelfedge_xy03_minimum2_7_axial2_611_route73') if r['plan'].start_with?('final_minimum2_7_axial2_611_route73')}
[[coarse,'broad73_minimum2_7_axial2_611_route73'],[native,'broad73_minimum2_7_axial2_611_route73_native']].each do |metrics,label|
 all=metrics.fetch('all_known_free');safe=metrics.fetch('reachable_safe')
 groups={'all_known_free'=>all,'reachable_safe'=>safe,'edge_or_disconnected'=>{'visible'=>all['visible']-safe['visible'],'total'=>all['total']-safe['total'],'gap_area_m2'=>all['gap_area_m2']-safe['gap_area_m2']}}
 groups.each do |name,group|
  rows<<{'plan'=>label,'min_range_m'=>metrics['minimum_range_m'],'max_range_m'=>metrics['maximum_range_m'],'waypoints'=>metrics['waypoints'],'sample_spacing_m'=>metrics['sample_spacing_m'],'target_set'=>name,'visible_samples'=>group['visible'],'total_samples'=>group['total'],'visibility_percent'=>format('%.6f',100.0*group['visible']/group['total']),'gap_area_m2'=>format('%.4f',group['gap_area_m2']),'min_goal_clearance_m'=>details['minimum_conservative_nominal_m'],'minimum_optical_depth_m'=>metrics['minimum_optical_depth_m']}
 end
end
CSV.open(File.join(asset,'coverage-comparison.csv'),'w'){|csv|csv<<comparison.headers;rows.each{|row|csv<<comparison.headers.map{|key|row[key]}}}
gap_set=->(path){CSV.read(path,headers:true).map{|row|[row.fetch('target_x_m'),row.fetch('target_y_m')]}.to_set}
old_gaps=gap_set.call(File.join(asset,'coverage-fine-gaps-baseline73-shelfedge-xy03.csv'));new_gaps=gap_set.call(File.join(asset,'coverage-fine-gaps.csv'))
coarse_identical=File.binread(File.join(asset,'coverage-gaps.csv'))==File.binread(File.join(asset,'coverage-gaps-baseline73-shelfedge-xy03.csv'))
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
pool=CSV.read(File.join(asset,'coverage-refinement-pool-baseline73-shelfedge-xy03.csv'),headers:true)
pool_headers=pool.headers+['purpose'];pool_rows=pool.map(&:to_h)
pool_rows.each{|row|row['final73_stop']=nil;row['final73_position_tolerance_m']=nil}
CSV.read(File.join(asset,'coverage-waypoints.csv'),headers:true).each do |waypoint|
 matches=pool_rows.select{|row|Math.hypot(Float(row.fetch('x_m'))-Float(waypoint.fetch('x_m')),Float(row.fetch('y_m'))-Float(waypoint.fetch('y_m')))<1e-8&&(Float(row.fetch('first_yaw_rad'))-Float(waypoint.fetch('first_yaw_rad'))).remainder(2*Math::PI).abs<1e-8}
 raise 'Ambiguous pool candidate' if matches.size>1
 if matches.empty?
  candidate={'pool_index'=>pool_rows.map{|row|Integer(row.fetch('pool_index'))}.max+1,
   'source'=>'map_geometry_broad_viewpoint','x_m'=>waypoint['x_m'],'y_m'=>waypoint['y_m'],
   'first_yaw_rad'=>waypoint['first_yaw_rad'],'position_tolerance_m'=>waypoint['position_tolerance_m'],
   'conservative_goal_clearance_m'=>waypoint['conservative_goal_clearance_m'],
   'minimum_range_m'=>native['minimum_range_m'],'minimum_optical_depth_m'=>native['minimum_optical_depth_m'],
   'purpose'=>'West-facing ordinary-gate central-aisle view selected from map geometry and accepted-disk clearance; no person-position selection.'}
  pool_rows<<candidate;matches=[candidate]
 end
 matches.first['final73_stop']=waypoint['waypoint'];matches.first['final73_position_tolerance_m']=waypoint['position_tolerance_m']
end
CSV.open(File.join(asset,'coverage-refinement-pool.csv'),'w'){|csv|csv<<pool_headers;pool_rows.each{|row|csv<<pool_headers.map{|key|row[key]}}}
validation=[
 'Offline broad73 route-asset regeneration; no ROS, simulator or person-position inputs.',
 "Coverage header SHA256: #{header_sha}","Map SHA256: #{source[:map_sha256]}",
 "Route: #{native['waypoints']} stops / #{native['waypoints']*8} planned views; nominal goals passed the map check.",
 "Coarse: #{coarse['all_known_free']['visible']}/#{coarse['all_known_free']['total']} known-free; #{coarse['reachable_safe']['visible']}/#{coarse['reachable_safe']['total']} safe; gap area #{coarse['all_known_free']['gap_area_m2']} m2.",
 "Native: #{native['all_known_free']['visible']}/#{native['all_known_free']['total']} known-free; #{native['reachable_safe']['visible']}/#{native['reachable_safe']['total']} safe; #{new_gaps.size} gaps, #{native['all_known_free']['gap_area_m2']} m2.",
 "Versus prior shelf-edge73: #{(old_gaps-new_gaps).size} gained and #{(new_gaps-old_gaps).size} lost native target centers.",
 "Maximum exact native-gap clearance: #{maximum_exact_gap_clearance} m. This does not prove a gap unoccupiable.",
 "Coarse gap bytes unchanged from prior shelf-edge73: #{coarse_identical}.",
 "Grid travel: #{details['four_connected_travel_before_return_m']} m before offline seed return + #{details['nominal_seed_return_m']} m return = #{details['total_nominal_grid_travel_m']} m.",
 'Index zero in route-legs.csv is the offline ordering seed; production records actual home. Grid distances omit within-cell connector lengths and turning costs.',
 "Arrival gates: #{details['tight_0_05']} at 0.05 m, #{details['critical_0_03']} at 0.03 m, #{details['ordinary_0_25']} at 0.25 m.",
 'Current map, route CSVs, residuals, histogram, goal disks, route legs and comparison are pinned by coverage-route-assets-reproduction.json.',
 'The previous current histogram was already stale (3512 native bins versus 3509 prior-route gaps); its exact bytes and unverified provenance remain archived.',
 'Fixed/common/global/body audits are separate. These nominal finite map figures do not prove complete coverage, recognition, localization, executed travel/scans or return home.',
 'full_coverage remains false; actual_execution_verified remains false.'
]
File.write(File.join(asset,'coverage-validation.txt'),validation.join("\n")+"\n")
artifact_names=%w[coverage-plan.svg coverage-plan.png coverage-metrics.json coverage-coarse-metrics.json coverage-route-details.json coverage-route-legs.csv coverage-gap-clearance-histogram.csv coverage-refinement-pool.csv coverage-validation.txt coverage-gaps.csv coverage-fine-gaps.csv coverage-waypoints.csv coverage-fine-waypoints.csv coverage-goal-disks.csv coverage-comparison.csv]
record={kind:'offline_broad73_route_asset_reproduction',source:source,route_waypoints:native['waypoints'],views:native['waypoints']*8,nominal_coarse:coarse,nominal_native:native,route_details:details,native_targets_gained_over_previous_shelfedge73:(old_gaps-new_gaps).size,native_targets_lost_over_previous_shelfedge73:(new_gaps-old_gaps).size,coarse_gaps_byte_identical_to_previous_shelfedge73:coarse_identical,maximum_native_gap_exact_clearance_m:maximum_exact_gap_clearance,artifact_sha256:artifact_names.to_h{|name|[name,hash_file.call(File.join(asset,name))]},historical_archive:'coverage-archive-baseline73-shelfedge-xy03.json',historical_header_sha256:'d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a',full_coverage:false,actual_execution_verified:false,ros_or_simulator_used:false,person_positions_used:false,rendered_png:true,png_visually_inspected:false,scope:'Nominal finite occupancy-map targets and four-connected grid travel only; fixed/common/global/body audits and actual camera/mission acceptance are separate.',commands:[
 'g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include search/test/coverage_map.cpp -o RUN/coverage_map',
 'g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include docs/coverage-tools/route-details.cpp -o RUN/route_details',
 'RUN/coverage_map MAP.pgm 8 --check RUN/coverage-plan.svg 5 RUN/coverage RUN/coarse-metrics.json > RUN/coarse.log',
 'RUN/coverage_map MAP.pgm 8 --check RUN/native.svg 1 RUN/coverage-fine RUN/native-metrics.json > RUN/native.log',
 'RUN/route_details MAP.pgm RUN/details > RUN/details.log',
 'ruby docs/coverage-tools/route-assets-record.rb RUN MAP.pgm'
],reproduction_note:'Before compilation save JSON mapping the header, coverage_map.cpp and route-details.cpp to their SHA256 under RUN/coverage-inputs.json; create RUN/details. RUN denotes one fresh output directory. CSV source identity is pinned by this artifact-hash record; SVG embeds its input hashes.'}
File.write(File.join(asset,'coverage-route-assets-reproduction.json'),JSON.pretty_generate(record)+"\n")
puts JSON.pretty_generate(record.reject{|key,_|%i[commands artifact_sha256 source].include?(key)})
