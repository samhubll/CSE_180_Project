# Demonstration checklist

These are preparation and observation items, **MANUAL/PENDING** until the
student performs them. Automated test results do not certify an oral explanation.
Only one terminal/process should own robot motion, entirely inside Gazebo.

## Build and start

Open the project inside `mrtp-jazzy`, then use Bash terminals:

```bash
cd /MRTP/CSE180/src/CSE_180_Project
bash scripts/project.sh build
bash scripts/project.sh warehouse
# Separate terminal: start the project RViz view only if one is not already open.
bash scripts/project.sh rviz
# Separate terminal: default full route; wrapper starts a detector only if absent.
bash scripts/project.sh mission full
```

The full mission can take a sustained run: allow travel, every compiled stop,
eight views per stop, turns, recovery and return. Its current actual route count
comes from the compiled header and result JSON. A subset never proves a full search.
The world launcher supplies legitimate initial localization; inspect it before
starting. Do not use Gazebo truth or `validation_initial_pose` to repair production.

For a stationary perception demonstration, stop the mission first and use:

```bash
bash scripts/project.sh detector
# Another terminal:
bash scripts/project.sh search
```

For an integration subset, explicitly label it smoke and use a fresh result:

```bash
bash scripts/project.sh smoke setup-logs/demo-smoke/result.json \
  -p smoke_waypoints:=2 -p smoke_start_index:=0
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

```bash
bash scripts/acceptance.sh --full --output-dir setup-logs/final-acceptance
bash scripts/render-report.sh FULL.json SCORE.json ENVIRONMENT.json COVERAGE.json
bash scripts/package-workspace.sh
```

Replace the four report arguments with actual final-run evidence paths; the
generator rejects smoke, mismatched source identities and absent measurements.
Render and visually inspect both report pages before recording a layout check.
Read the per-requirement acceptance matrix and its exit status. A required
FAIL/BLOCKED/MANUAL-PENDING means overall incomplete. Verify the workspace ZIP's
integrity, expected package/config/report paths, hash and separate extracted
source build. Do not upload to the course submission system through this checklist.
