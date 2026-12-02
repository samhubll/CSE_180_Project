# Mission validation protocol and acceptance thresholds

This is the protocol for the final autonomous implementation. It is not a
claim that a smoke test, full route, added-person scenario or acceptance suite
has passed. Actual runs need their own source identity, scenario ID, commands,
JSON results and failure records. The independent fixture catalog is
[scenarios.json](scenarios.json); production search does not read that file.

The original assignment's unknown count, 0.6 m merging, distinct-image
confirmation and approximately 0.5 m horizontal scoring requirements remain
in force. A successful default-world search alone does not prove complete
coverage or success for unknown placements.

The current compiled full route has **74 stops × 8 headings = 592 required
views**. Settling and minimum dwell alone take at least **1480 simulated
seconds**, before navigation, turning, delayed-input drain and home return.
The current conditional coverage model uses radial camera range **2.7–8 m**
and a separate optical-axis depth **at least 2.611 m**. See
[coverage-plan.md](coverage-plan.md) for shelf occlusions, remaining floor
gaps and sensitivity to achieved pose; exact planned geometry cannot certify
the actual mission's coverage.

## Thresholds fixed before mission tests

| Check | Declared threshold and behavior |
| --- | --- |
| Simulation clock | `use_sim_time=true`; at least 1 simulated second of progression before starting; 3 wall seconds without progression fails the active mission. |
| Readiness | At most 90 wall seconds to obtain the map, localization, live streams, required TF and Nav2 action/parameter servers. |
| Map/localization | `/map` must contain finite valid map geometry in `map`. Check `/amcl` as a topic first; this installation is expected to expose the actual pose on parameterized `/amcl_pose`, `geometry_msgs/msg/PoseWithCovarianceStamped`, with reliable/transient-local publication. Record the live graph and QoS; a node named `amcl` is not a pose topic. |
| AMCL | Finite pose, normalized quaternion, finite covariance, `map` frame, source age at most 60 simulated seconds. Diagonal xy covariance at most 0.25 m² and yaw at most 0.12 rad². Accept diagonal roundoff down to -1e-9; more negative values fail. Small covariance does not establish ground-truth accuracy. |
| Localization epoch | A `map <- odom` translation change over 0.5 m or yaw change over 0.35 rad is an explicit discontinuity. Quarantine incompatible perception state, invalidate the recorded-home epoch and fail/restart explicitly; never use Gazebo truth to repair production localization. |
| Laser/map consistency | Transform laser returns through exact scan-source-time TF into the legitimate map. The declared local quality domain is finite returns within the sensor bounds and `scan_quality_range_m=8.0` m. Require at least 40 known finite hits, median occupied-cell residual at most 0.20 m and p90 at most 0.50 m; update at least every 2 simulated seconds. Retain the full sensor-range residuals (software cap 30 m; observed sensor maximum 20 m) separately as diagnostics, with `used_for_readiness=false`. Unknown/out-of-map hits are recorded but provide no residual. This diagnostic does not prove global pose accuracy. |
| Input freshness | RGB, depth, calibration and processed detections must be at most 5 simulated seconds old at mission readiness; odometry at most 0.5 seconds. Reject source times over 0.1 seconds in the future. |
| Person projection | Same source-image headers; registered camera; nearest depth within 0.020 seconds; central 50% ROI, at least 25 valid pixels and 25% support; finite median depth and calibrated pinhole projection; TF at the nonzero image timestamp. The 8-second/160-frame production depth history remains bounded. |
| Detector settings | YOLOv8n CPU, one thread, requested 640 inference size, 2 simulated Hz cap, confidence 0.5 in both detector and search. Measure actual rate and latency under mission load. |
| Navigation | A successful position-only MRTP `GoToPose` uses inner xy `min(0.10 m,0.4×outer gate)` and Nav2 yaw allowance 3.2 rad, then a stopped actual outer-xy check and separate MRTP `Spin` align the required heading when needed. Actual view/home xy/yaw acceptance remains unchanged. Normal alignment consumes no retry by itself; failures/corrections retain the bounded shared budget. At most two attempts, 240 wall seconds per navigation action, 45 wall seconds per spin, and 5 wall seconds for goal-tolerance configuration. A failed/cancelled/rejected/timed-out required goal cannot earn route credit. |
| Waypoint xy | Use each compiled waypoint's `position_tolerance_m`; preserve tight viewpoints' 0.05 m gates. Do not substitute the looser ordinary 0.25 m tolerance. |
| Heading and stationarity | Yaw within 10°; linear odometry speed at most 0.02 m/s and absolute angular speed at most 0.03 rad/s. Odometry must bracket image time within 0.15 seconds on each side; use the larger bracketing speed. The control pose uses the newest common fresh TF/odometry time, at most 0.3 seconds old; image poses still use their exact source time. Update gaps over 0.5 seconds reset evidence. |
| View credit | At least 0.5 simulated seconds settling followed by at least 2.0 seconds stationary dwell, and at least two distinct processed image stamps captured after settling. Validate each image's map pose/heading at its source time. Empty arrays count as processed views and create no people. Duplicate, transit and previous-heading images do not count. Movement or invalid pose resets evidence. Bound a view to 20 wall seconds including resets. |
| Finalization | After all required views, drain eligible delayed observations for 5 simulated seconds, then freeze final people. Record home from actual localized map xy/yaw before any mission movement. Return to that recorded pose with successful action, xy error at most 0.25 m, yaw error at most 0.10 rad, and observed stopped motion. Failed home return cannot produce `completed`. |
| Independent scoring | One-to-one maximum-cardinality/minimum-error matching; each truth person must have exactly one confirmed estimate within 0.5 m, based on at least two distinct source images. Report misses and every extra/duplicate track. Do not match multiple estimates to one truth person. |

Threshold changes require an explicit reason and new affected evidence; do
not loosen them after seeing a failed required result. The former **3.2–8 m**
annulus remains historical baseline evidence. The current **2.7–8 m radial /
2.611 m optical-depth** limits follow the repeated near trials recorded in
[near-range-validation.md](near-range-validation.md), while retaining the
original 2.058 m failures. Those mostly on-axis observations do not establish
near-range recognition throughout the full field of view. Neither cutoff may
be removed to conceal geometric gaps or close-person failures.

## Build and identify the tested configuration

```bash
bash scripts/project.sh build
source scripts/ros-env.bash
cd "$CSE180_WS"
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 python3 -m colcon test \
  --packages-select search detector --return-code-on-test-failure \
  --event-handlers console_direct+
python3 -m colcon test-result --test-result-base build/search/test_results --verbose
python3 -m colcon test-result --test-result-base build/detector --verbose
cd "$CSE180_PROJECT_ROOT"
git rev-parse HEAD
ruby scripts/acceptance-results.rb --identity
```

The source identity hashes production code, test collectors, route/configuration,
build definitions, scripts and detector dependency settings. It excludes report
text and measured outcomes to avoid a self-referential result hash. Changing
code after a run invalidates its evidence until the affected final checks are
repeated. Save each run under a new directory; preserve failed attempts.

## Progressive live runs

Use the documented warehouse/detector commands, with one owner of simulator
motion. Inspect and reuse the existing world and detector when already
running; launch the following only when each owned process is absent. Stop
old mission/teleop publishers and goals before starting. From a sourced
project terminal, in separate terminals:

```bash
bash scripts/project.sh warehouse
bash scripts/project.sh rviz
ros2 run detector detector --ros-args -p use_sim_time:=true \
  -p confidence_threshold:=0.5 -p cpu_threads:=1 -p inference_size:=640 \
  -p max_rate_hz:=2.0 -p log_performance:=true
```

Create a new evidence directory and record the identity before running search:

```bash
run_dir="$CSE180_PROJECT_ROOT/setup-logs/final/default-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir "$run_dir"
identity=$(ruby scripts/acceptance-results.rb --identity)
printf '%s\n' "$identity" >"$run_dir/source-identity.txt"
# A smoke subset is an integration check; it is never a full search.
bash scripts/run-mission.sh smoke "$run_dir/smoke.json" \
  -p smoke_waypoints:=2 -p smoke_start_index:=0 -p amcl_topic:=/amcl_pose
# Inspect the smoke result and home return before proceeding to the full route.
# The wrapper refuses old result paths and records the current source identity.
bash scripts/run-mission.sh full "$run_dir/full.json" -p amcl_topic:=/amcl_pose
```

Do not run those two search commands concurrently. Preserve the full command,
stdout/stderr, source identity, result JSON and adjacent action/event files.
Record the actual route count from the final compiled header and verify every
required waypoint/heading against execution records. Never rename a shortened
route, synthetic fixture or planner-only result as a complete warehouse run.
Observe `/search/mission_status` while running; it is the mission-state topic.
The wrapper retains `.mission.log` and the node writes adjacent action/event
files. A failed smoke repeat requires a focused correction and fresh repeat,
not automatic escalation to a long full run.

## Independent read-only environment and motion capture

The C++ `environment_probe` sends no motion goals, publishes no people and
reads no Gazebo truth. It checks received map/localization/camera data, source
headers, depth timing, image-time TF availability, actual node parameters,
finite marker snapshots and independent detector arrival age. It splits
processed-image measurements by image-time odometry into moving and stationary
phases. Histories, pending retries and output samples are bounded. Missing
required streams or unresolved in-window source history produce failed checks.

During a stationary mission/readiness interval:

```bash
ros2 run search environment_probe --ros-args -p use_sim_time:=true \
  -p duration_wall_sec:=15.0 -p amcl_topic:=/amcl_pose \
  -p source_identity:="$identity" -p output_path:="$run_dir/environment.json"
```

During an independently started actual transit/turn:

```bash
ros2 run search environment_probe --ros-args -p use_sim_time:=true \
  -p duration_wall_sec:=60.0 -p require_motion:=true -p amcl_topic:=/amcl_pose \
  -p source_identity:="$identity" -p output_path:="$run_dir/motion-environment.json"
```

`require_motion=true` also requires at least two processed images captured
while the robot is actually moving. The collector cannot turn the robot to
make that condition true. It allows one bounded wall second of final pending
input drain. Startup sources captured before its own TF/header history are
counted separately rather than called corrupted headers. Its source/latest-TF
comparison is a **hypothetical 3 m ray displacement**, not a person accuracy
measurement. Its booleans describe independent received-data checks; corroborate
production image-time localization with actual search logs and tests.

Equal RGB/depth dimensions and frames alone do not prove registration. Retain
the active single-sensor model/bridge inspection in
[sensor-contract.md](sensor-contract.md). The probe reports actual `32FC1`
values and no-return counts; meter units are based on that verified sensor.
Finite marker numbers alone also do not prove RViz rendered them. Save actual
RViz/Gazebo screenshots and visually inspect the display.

## Required scenarios and failure injections

The catalog locks ordinary added-person, partial shelf-occlusion and previously
weak-pocket placements before scored execution. Confirm the specified visible
conditions from actual source images and record native Gazebo placement only
in independent validation evidence. A bad spawn/collision or failure to achieve
the locked partial-occlusion condition is an explicit setup failure; it must
not be relabeled as a passed diagnostic after seeing the result.

The [protocol v2](added-placement-protocol.md), declared before any added-case
execution, requires a separate `default-world` full run, then
`added-combined-second-start`: all three added fixtures plus both defaults in
one full search from a legitimately reached second home. E1–E4 explicitly
share that mission; the original isolated variants are archived **UNRUN**.
Use unique result paths and fresh tracks. Production receives no truth file or
expected count. Navigate legitimately first and record the actual second home,
at least 1 m from the default run's actual home. Score completed or failed
runs independently, retaining both:

```bash
ros2 run search score_mission "$run_dir/full.json" \
  "$CSE180_PROJECT_ROOT/docs/scenarios.json" default-world "$run_dir/score.json"
```

After successful smoke integration, prepare the default case with
`bash scripts/scenario-fixture.sh --restore-defaults` and save a new native
snapshot before its fresh full run. For the combined case, restore defaults,
use `--spawn added-combined-second-start`, save all three native placements
and their individual source-image visibility evidence, then run a fresh full
mission and score all five people with that same scenario ID. Ordinary
full-body visibility and the locked partial-occlusion condition remain required.
Use `--remove added-combined-second-start` after the
mission. The bounded helper records its exact requests and native state;
follow [scenario-fixture.md](scenario-fixture.md). A service acknowledgement
without verified native insertion is a setup failure. Do not score a scenario
whose required visibility/occlusion condition was not actually observed.

The scorer returns nonzero for a failed/incomplete mission even when some
people match accurately. Its synthetic `--self-test` checks matching mechanics
only and is never full-world evidence.

For temporary obstacles, unreachable goals, detector/depth/TF interruption,
clock stall, localization discontinuity and cancellation, record the exact
fixture/command and onset/removal times before interpreting the result. The
catalog states each expected bounded response. Use simulation-only fixtures;
keep all motion under the single simulator owner's control. Do not terminate
unrelated processes or secretly truth-seed AMCL. Verify stopped odometry and
owned-goal/process cleanup, then restore the temporary change and repeat the
affected successful path. A missing view or failed return must stay incomplete.
The close-pair diagnostic reports the mandated 0.6 m merge rule's limitation
and does not replace any required added-person success case.

## Final matrix and packaging

```bash
bash scripts/acceptance.sh --full --output-dir setup-logs/final-acceptance
bash scripts/package-workspace.sh
```

Full acceptance runs fresh build/scoped checks and requires recorded evidence
for all 34 mandatory gates. It exits nonzero while any required gate is failed,
blocked, pending or stale. `--automated` can report automated success with
**OVERALL INCOMPLETE**; it cannot certify the observed full mission, report
layout, RViz rendering or student's oral explanation. `--evaluate-only` is
explicit evidence evaluation and does not rerun builds or scenarios.

The archive command includes the entire workspace's required sources/configs
and report, inventories all source packages, verifies ZIP integrity/paths, then
extracts separately and rebuilds all archived packages. Build/install/log trees,
raw setup logs, model blobs, caches, Git metadata and credential files are
documented exclusions. External MRTP/ROS and the detector environment must be
available; the extracted build clears the original CSE180 prefix variables.
`--no-extracted-build` leaves packaging incomplete and returns nonzero. The
ZIP and its hash/verification records remain outside `/MRTP/CSE180`.
