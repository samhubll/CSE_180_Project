#!/usr/bin/env ruby
# Publish concise offline results. Raw per-cell files stay in the chosen /tmp root.
require 'csv'
require 'json'
require 'digest'
require 'fileutils'
abort 'publish-global-audit.rb ROOT SCENE.json BODIES.json OUTPUT.json' unless ARGV.size == 4
root, scene, bodies, output = ARGV
read = ->(relative) { JSON.parse(File.read(File.join(root, relative))) }
sha = ->(path) { Digest::SHA256.file(path).hexdigest }
profiles = {}
%w[wide-lower planar-lower planar-upper].each do |profile|
  %w[0 0.46].each do |radius|
    name = "#{profile}-r#{radius}"
    profiles[name] = read.call("#{name}/summary.json")
  end
end
body_counts = {}
%w[MaleVisitorOnPhone casual_female].each do |name|
  rows = CSV.read(File.join(root, 'body-cell', "#{name}.csv"), headers: true)
  retained = rows.reject { |row| row['all_yaws_proven_collision'] == '1' }
  body_counts[name] = {
    tested: rows.size,
    all_yaw_whole_cell_collision_proven: rows.size - retained.size,
    nonexcluded_internal: retained.count { |row| row['internal'] == '1' },
    nonexcluded_exterior: retained.count { |row| row['internal'] == '0' }
  }
end
inputs = [scene, bodies, 'search/include/search/coverage_plan.hpp',
          '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm',
          'docs/assets/coverage-fine-gaps.csv',
          'docs/data/coverage-upper-band-declaration.json',
          'docs/coverage-boundary-tools/fixed-includes.json']
sources = %w[global-cell-envelope.hpp global-floor-audit.cpp global-floor-refine.cpp
             global-3d-cell-proof.cpp global-3d-cell-proof-tests.cpp
             select-global-body-cells.rb publish-global-audit.rb source-visual-bounds.rb
             source-visual-bounds-assimp.cpp body-occupancy.cpp
             joint-cell-proof.cpp].map { |name| "docs/coverage-tools/#{name}" }
sources += %w[docs/coverage-boundary-tools/geometry.hpp
              docs/coverage-boundary-tools/extract-scene.rb
              docs/coverage-tools/extract-body-fixtures.rb]
configs = %w[
  /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/create3.urdf.xacro
  /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro
  /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/sensors/camera_bracket.urdf.xacro
  /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro
  /opt/ros/jazzy/share/nav2_minimal_tb4_sim/configs/tb4_bridge.yaml
]
raw = %w[all/unproved.csv refined/unproved.csv selection/targets.csv]
raw += %w[MaleVisitorOnPhone casual_female].map { |n| "body-cell/#{n}.csv" }
raw += profiles.keys.map { |n| "#{n}/results.csv" }
data = {
  scope: 'Offline whole-cell/source-pose geometry; not recognition, ROI depth or mission acceptance',
  unchanged_route_stops: 73,
  original_map_only_native_misses: 3509,
  original_nominal_sampled_gap_area_m2: 3.1581,
  prior_zero_residual_certificate_scope: 'Only the internal source-body subset of the original 3509 nominal misses',
  all_knownfree_continuous_2d: read.call('all/summary.json'),
  body_wholecell_classification_on_2d_unproved: body_counts,
  refined_same_gate_outer_camera_envelope: read.call('refined/summary.json'),
  internal_nonexcluded_union: read.call('selection/selection.json'),
  conditional_3d_profiles: profiles,
  declared_source_visual_bounds: read.call('source-visual-bounds.json'),
  upper_band_predeclaration: JSON.parse(File.read('docs/data/coverage-upper-band-declaration.json')),
  tests: {
    column: read.call('tests-column/tests.json'),
    cylinder: read.call('tests-cylinder/tests.json'),
    failed_initial_synthetic_fixture_attempt_preserved: true,
    failure_reason: 'Empty synthetic enclosing-box name; fixture corrected, then tests rerun',
    finite_samples_are_not_continuous_proof: true
  },
  dependencies_observed: {
    gxx: '13.2.0', ruby: '3.2', libqhull_dev: '2020.2-6build1',
    optional_libassimp_dev: '5.3.1+ds-2build1'
  },
  input_sha256: inputs.to_h { |path| [path, sha.call(path)] },
  portable_source_sha256: sources.to_h { |path| [path, sha.call(path)] },
  local_tf_configuration_sha256: configs.to_h { |path| [path, sha.call(path)] },
  raw_result_sha256: raw.to_h { |relative| [relative, sha.call(File.join(root, relative))] },
  virtual_tf_pinned_primary_sources: {
    gazebo_sim_8_11_0: 'https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8_8.11.0/src/systems/diff_drive/DiffDrive.cc',
    amcl_1_3_12: 'https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/amcl_node.cpp',
    bridge_tf_1_0_22: 'https://raw.githubusercontent.com/gazebosim/ros_gz/1.0.22/ros_gz_bridge/src/convert/tf2_msgs.cpp',
    bridge_pose_1_0_22: 'https://raw.githubusercontent.com/gazebosim/ros_gz/1.0.22/ros_gz_bridge/src/convert/geometry_msgs.cpp'
  },
  limitations: [
    'Original sampled map gaps and all exterior body candidates remain explicit',
    'Not-excluded cells are not certified free body placements',
    'Continuous enclosure uses floating arithmetic with stated outward margins',
    'Virtual planar TF inference does not bound physical rendered pose or AMCL registration error',
    'Fixed collision surfaces are not proved to enclose all visual occluders',
    'Optional 0.46m radius is a declared cached-source visual bounding cylinder, not a universal body size',
    'Upper band visibility does not establish central-ROI depth support or actual detector recognition',
    'Only the 2576-cell internal union received the 3D test; earlier 2D-certified cells are not globally 3D-framing certified',
    'Residues are unproved; no continuous inherent-unobservability certificate was obtained',
    'No route, perception, runtime gate or production source identity changed in this docs-only audit'
  ],
  actual_render_domain_verified: false,
  central_roi_depth_support_verified: false,
  actual_recognition_verified: false,
  E7_status: 'PENDING', E7_pass_claimed: false, full_coverage: false
}
FileUtils.mkdir_p(File.dirname(output))
File.write(output, JSON.pretty_generate(data) + "\n")
puts "Wrote #{output} (#{sha.call(output)})"
