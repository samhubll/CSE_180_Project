# Demonstration checklist

These are preparation and observation items, **MANUAL/PENDING** until the
student performs them. Automated test results do not certify an oral explanation.
Only one terminal/process should own robot motion, entirely inside Gazebo.
This checklist follows the original README assignment. A build, focused check
or short person trial does not establish the required actual full search and
return home. Do not launch these examples while another full mission is active.

## Build and start

Open the project inside `mrtp-jazzy`, then use Bash terminals:

```bash
cd /MRTP/CSE180/src/CSE_180_Project
bash scripts/project.sh build
demo_root="/tmp/cse180-demo-$(date -u +%Y%m%dT%H%M%SZ)"
# Start a warehouse only if one is not already running.
bash scripts/project.sh warehouse "$demo_root/warehouse" \
  headless:=True use_sim_time:=true
# Separate terminal: start the project RViz view only if one is not already open.
bash /MRTP/CSE180/src/CSE_180_Project/scripts/project.sh rviz
# Separate terminal: default full route; wrapper starts a detector only if absent.
# Set demo_root to the same absolute directory in that terminal.
bash /MRTP/CSE180/src/CSE_180_Project/scripts/project.sh mission full \
  "$demo_root/mission.json"
```

The full mission can take a sustained run: allow travel, every compiled stop,
eight views per stop, turns, recovery and return. Its current actual route count
comes from the compiled header and result JSON. A subset never proves a full search.
The world launcher supplies legitimate initial localization; inspect it before
starting. Do not use Gazebo truth or `validation_initial_pose` to repair production.

For a stationary perception demonstration, stop the mission first and use:

```bash
# Reuse an existing detector; start this only if none is running.
bash scripts/project.sh detector
# Another terminal:
bash scripts/project.sh search
```

For a **one-waypoint demo subset**, use a new absolute output path. This shows
navigation/scanning/home integration; it may see no person and never replaces
the completed full-run result or default-person error table:

```bash
demo_smoke="/tmp/cse180-demo-smoke-$(date -u +%Y%m%dT%H%M%SZ)"
bash /MRTP/CSE180/src/CSE_180_Project/scripts/project.sh smoke \
  "$demo_smoke/result.json" -p smoke_waypoints:=1 -p smoke_start_index:=0
```

Do not run full, smoke, perception-only search and teleop simultaneously.
The wrapper preserves existing results; choose a new path on subsequent runs.

## Explain and show

- [ ] In Gazebo, observe actual autonomous movement. In RViz, observe the map,
  robot localization and confirmed green map markers with Global Status Ok.
  Save screenshots as observation evidence; finite marker coordinates alone
  do not prove the GUI rendered.
- [ ] Identify RGB, depth, calibration and detection topics and their ROS types.
  Show the actual registered camera calibration and explain why equal image
  dimensions by themselves would not prove registration.
- [ ] Explain optical x right, y down, z forward versus the mobile base's
  x forward, y left, z up. Show `base_link` to optical TF.
- [ ] Derive `X=(u-cx)*d/fx`, `Y=(v-cy)*d/fy`, `Z=d`. Identify K entries and
  distinguish optical-axis depth from horizontal or Euclidean range.
- [ ] Explain meter-valued `32FC1`, observed no-return `+inf`, invalid-value
  filtering, the clipped central box ROI, median and minimum valid support.
- [ ] Explain preserved image headers, bounded depth matching and image-time TF.
  During a turn, an old detection needs the old camera pose. A latest transform
  can move the estimated person even when the person remains still.
- [ ] Explain the configurable map-height band, currently [-0.25, 2.5] m,
  applied after image-time TF and before tracking. It assumes the course's flat
  floor near map z=0; elevated people need adjusted limits. It is separate from
  optical depth and cannot reject every false point at a plausible height.
- [ ] Explain the 0.6 m association boundary, running position update and
  confirmation from two distinct source images. Repeated boxes in one image
  do not count twice. Two close people can merge under the mandated rule;
  read the actual close-pair diagnostic instead of promising separation.
- [ ] Show the annotated route and remaining gaps. Explain its measured near/far
  range, FOV, shelf occlusion, overlapping stops and achieved-pose tolerances.
  Finding default people does not prove complete unknown-placement coverage.
- [ ] Explain AMCL versus `/map`, actual pose topic/QoS and map/odom/base TF.
  Small covariance does not prove accuracy; distinguish a map/scan consistency
  diagnostic from independent truth scoring. Never claim a hidden truth reset.
- [ ] Show the mission state and a completed view's exact source stamps.
  Explain stopped settling/dwell and why delayed transit/old-heading frames
  cannot count. Empty arrays complete views without creating people.
- [ ] Show the recorded starting map xy/yaw and actual return xy/yaw errors.
  Explain action outcomes, bounded retries, wall watchdogs, localization epochs
  and why a failed view or failed return means incomplete.
- [ ] Show the final stable IDs, coordinates and distinct-image counts, and the
  independent one-to-one default-world table with misses/extras retained.
- [ ] Explain at least one recorded failure, its evidence and the focused fix
  or remaining limitation. Distinguish old stationary trials from full missions.

## Stop and verify

```bash
bash scripts/project.sh cancel
# Or Ctrl+C in the owned mission terminal; wait for cancellation/cleanup.
ros2 topic echo /odom --once
```

Verify fresh stopped odometry, no outstanding owned goal or leftover teleop,
and the result's cleanup status. Stop owned standalone detector/RViz terminals
with Ctrl+C when finished. Preserve the course warehouse process if still useful.

## Evidence and submission checks

Use the actual completed default full run and its final source configuration.
Retain missed views, failed attempts, actual return errors and any misses or
extra tracks. Added-person observations may be bounded trials; record their
actual images, estimates/errors and limitations without claiming another full
mission. No second full mission or second starting home is required here.

Replace the absolute default-run directory below with the actual final run.
The environment JSON must be from that same source configuration. The score
command reads validation truth; the production search does not.

```bash
project=/MRTP/CSE180/src/CSE_180_Project
source "$project/scripts/ros-env.bash"
default_run=/tmp/cse180-validation/REPLACE_WITH_COMPLETED_DEFAULT_RUN
demo_stamp=$(date -u +%Y%m%dT%H%M%SZ)
report_run="/tmp/cse180-assignment-report-$demo_stamp"
mkdir -m700 "$report_run"
/MRTP/CSE180/install/search/lib/search/score_mission \
  "$default_run/mission.json" "$project/docs/scenarios.json" \
  default-world "$report_run/default-score.json"
bash "$project/scripts/render-report.sh" \
  "$default_run/mission.json" "$report_run/default-score.json" \
  "$default_run/performance.json" "$project/docs/assets/coverage-metrics.json" \
  "$project/docs/report-final-$demo_stamp.pdf"
# After visually inspecting the rendered pages, package the whole workspace.
# Keep new ZIP/extraction paths outside /MRTP/CSE180.
bash "$project/scripts/package-workspace.sh" \
  --archive "/MRTP/submissions/CSE180-final-$demo_stamp.zip" \
  --extract-dir "/tmp/CSE180-final-extracted-$demo_stamp"
```

The report generator rejects smoke, mismatched source identities and absent
measurements. It can also render an honestly failed full run: PDF generation
alone is not mission success. Verify the final default table, actual home
return, at most two pages, readable map/text and no clipping. Inspect the PNG
pages in the render directory printed by the command; retain PDF provenance.
The unique final PDF above lies inside the workspace so packaging includes it.
Verify ZIP integrity, every workspace source package/configuration, final PDF,
hash and the separate extracted build. Do not skip that build or upload through
this checklist. Preserve nonzero failures rather than calling them success.

**Optional historical diagnostics:** `scripts/acceptance.sh --full` and its
34-gate matrix belong to the older expanded closeout plan. They are not a
completion prerequisite under the current README-only scope. Keep existing
results labeled with their original scope; do not turn pending diagnostics
into claimed measurements. The oral checklist above remains manual.
