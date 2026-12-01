# Finish the CSE180 warehouse-search project

Paste the prompt below into Codex with this repository open. It covers the
remaining project, including a final end-to-end acceptance test. Completion
must be supported by observed results; this prompt is not evidence that the
project already passes.

---

You are continuing my CSE180 final project, **Search the warehouse**. Finish
the remaining implementation, fix concrete problems discovered in testing,
validate the complete robot mission, prepare the report and entire-workspace
ZIP, and leave a reproducible demonstration. Do the work, not just a plan.

Build on the existing, measured implementation. Do not restart the project,
replace working components without evidence, or stop after a smoke test.
Proceed through implementation, actual Gazebo runs, corrections, final
testing and submission preparation. Ask only for information, credentials
or decisions that genuinely cannot be obtained from the repository or tools.
If something is blocked, complete independent work and state the exact
blocker. Never manufacture measurements or turn an untested item into PASS.

## 1. Read the existing work before changing it

Read `AGENTS.md`, `README.md`, `SETUP.md`, `ROADMAP.md`, and these records:

- `docs/sensor-contract.md`
- `docs/perception.md` and `docs/perception-validation.md`
- `docs/detector-range.md` and `docs/data/detector-trials.csv`
- `docs/coverage-plan.md`, its map assets and waypoint/path-check CSVs
- `search/include/search/coverage_plan.hpp`
- The current search, perception, detector, test and launch/task sources
- MRTP's actual Navigator header and implementation

Inspect Git status, branch, remotes and history. The reported baseline commits
are `cd7edf3` (perception), `748b40d` (detector measurements), and `0c32426`
(coverage). Verify the current checkout rather than assuming it matches.
Preserve unrelated work. Reconcile stale descriptions such as "readiness
starter" with the actual implementation when updating documentation.

Environment:

- Docker container: `mrtp-jazzy`; display: noVNC at `http://localhost:8080/vnc.html`.
- Repository: `/MRTP/CSE180/src/CSE_180_Project`.
- Project workspace: `/MRTP/CSE180`; MRTP workspace/overlay: `/MRTP/MRTP`.
- ML environment: `/opt/cse180-project-venv`.
- Build from the repository with `bash scripts/project.sh build`.
- Source `scripts/ros-env.bash` before standalone ROS commands.
- On Windows, use the existing Docker/VS Code helpers; ROS runs inside Linux.

The original assignment README is the specification. Preserve it. The supplied
deadline is December 11 at 11:59 pm; prioritize completion and a reproducible
demo rather than cosmetic refactoring.

## 2. Apply the course FAQ and project constraints

The instructor supplied this additional context:

- The robot's pose estimate is provided through `/amcl`.
- The environment map is provided through `/map`.
- Walls and shelves stay fixed, but other environment variations must be
  detected and handled during execution.
- Nav2 is optional; MRTP's `navigation` package is encouraged.
- Any suitable pretrained person detector is allowed.

Discover the actual live AMCL pose topic, message type and QoS. Check `/amcl`
first; if this installation exposes the pose under another name, such as
`/amcl_pose`, verify that from the ROS graph, parameterize the actual name,
and document the difference. Do not confuse an AMCL node name with a topic.
Use `/map`, legitimate localization inputs and map-frame TF in production.

Continue with this repository's MRTP Navigator/Nav2 architecture because it
already fits the assignment. Do not present that choice as a new instructor
requirement. Retain the measured YOLO setup unless tests justify a change.

The search node and robot-side navigation, geometry and validation collectors
must be C++. Python is allowed for the detector. Bash may orchestrate builds,
processes and tests. Keep the code understandable for a student demonstration.
Use `use_sim_time:=true` on every simulation-facing project node, including
Navigator. All movement and placement experiments must stay inside Gazebo.

Do not use Gazebo robot/person truth, entity lists or known person counts in
the production detector, mission, localization, waypoint selection, recovery
or stopping conditions. Independent test fixtures may use truth for scoring.
Keep that boundary explicit in code, launch commands and documentation.

## 3. Preserve the verified perception baseline

The existing C++ perception slice matches source-image timestamps to buffered
depth, takes robust valid ROI depth, projects calibrated optical points,
queries image-time TF into `map`, merges within 0.6 m, confirms on distinct
images, and publishes stable RViz markers. Preserve those behaviors and tests.

Known settings and observations to recheck under the full mission workload:

- Registered RGB/depth: 320 x 240; RGB `rgb8`, meter depth `32FC1`.
- Optical frame: `oakd_rgb_camera_optical_frame`; x right, y down, z forward.
- CPU YOLOv8n; confidence 0.5 in BOTH detector and search; one CPU thread;
  requested inference size 640; observed inference tensor `[1,3,480,640]`.
- Detector cap 2 Hz in simulated time. Actual sustained rate and latency must
  be measured during navigation, not inferred from that cap.
- Approximately 20 ms depth matching tolerance, bounded 8-second/160-frame
  history and a configured maximum image age; inspect current parameter values.
- Required projection: `X=(u-cx)*d/fx`, `Y=(v-cy)*d/fy`, `Z=d`.
- Source headers must survive on arrays and boxes. No latest-TF fallback for
  localizing delayed detections. Missing historical input must retry or reject.
- Preserve central-ROI clipping, valid support, finite checks, distinct-image
  confirmation, stable IDs and reset behavior. Do not count duplicate boxes
  from one image as multiple confirmations.

The measured usable range is conditional. The coverage model uses 3.2-8 m,
not the sensor's 0.3-100 m clipping interval or one favorable ~20 m frontal
detection. A ~2.058 m trial missed all ten images; do not silently remove the
near cutoff to improve a coverage percentage. Recognition and successful map
localization are separate requirements.

## 4. Implement the complete autonomous mission

Create explicit, inspectable mission states for startup/readiness, recording
home, traveling, arrival verification, turning, settling, collecting views,
recovery, returning home, finalizing, completed and failed/cancelled. Keep the
state machine small and testable; use existing components rather than a broad
framework rewrite.

Before starting motion, verify simulated clock progression, the map, current
AMCL pose/covariance, the required TF chain, Nav2 servers and live sensor and
detector streams. Check finite values, frames, freshness and reasonable
readiness thresholds. Record those thresholds. Small AMCL covariance alone
does not prove accurate localization.

Record the ACTUAL localized starting position and orientation in `map` after
readiness and before mission movement. That is the return pose. The route's
nominal seed `(2.12,-21.3)` is not an acceptable hardcoded home pose. A
legitimate configured launch initial pose may initialize AMCL; do not query
Gazebo truth to initialize or repair production localization.

Use MRTP Navigator methods such as `GoToPose`, `Spin`, `IsTaskComplete`,
`GetResult` and `CancelTask`, after inspecting their actual behavior. Handle
rejected, aborted, cancelled and timed-out actions separately from success.
Bound retries and recovery; an unreachable waypoint must not hang forever or
be silently marked visited.

Navigator spins internally. Keep perception callbacks, depth/TF reception and
detector processing alive while navigation waits. Avoid attaching Navigator
to an executor that conflicts with its internal spins. If threads are used,
synchronize shared mission/perception state and shut them down cleanly.
Some existing Navigator waits are unbounded: simulated-time deadlines alone
will not solve stalled-clock or blocked-call failures. Provide real wall-time
watchdogs and an effective cancellation/process-cleanup strategy.

Never credit navigation merely because a planner returned a path. Confirm
actual action outcome and achieved pose. Correct arrival/heading errors or
record the view as missed and the mission as incomplete.

## 5. Execute real, evidence-based scans

The current `search_coverage::warehouse_waypoints()` route has 52 stops and
eight headings per stop, spaced 45 degrees apart. Its policy requires:

- Actual map xy error within each waypoint's `position_tolerance_m`: currently
  0.25 m ordinarily, 0.05 m at the three tighter viewpoints, stops 19/24/27.
- Actual base yaw within 10 degrees of the intended heading.
- Robot stationary, then at least 0.5 simulated seconds settling.
- At least 2.0 simulated seconds stationary dwell after settling.
- At least two distinct processed source-image stamps CAPTURED after settling
  at that valid pose/heading, with the necessary outputs actually received.

Use image-time pose/heading to validate source images, not their delayed
arrival pose. Transit frames and frames from the previous heading must not
earn stationary scan credit. Reset settling/evidence when movement or pose
gates invalidate the view. Give missing image evidence a bounded timeout.

EMPTY detection arrays must count as processed views without creating people.
A mission that needs positive detections to finish a view will hang in empty
areas. The current localizer only queues nonempty arrays: implement a separate
validated processed-image evidence path for mission scanning.

After the last actual view, allow bounded processing of eligible delayed
observations before freezing the final result. Return to the recorded home
position AND orientation, verify actual return error against predeclared
configured tolerances, stop the robot, and print/export the final confirmed
people with stable ID, map coordinates and distinct-image observation counts.
Do not stop when two people have been found: production does not know the count.
If home return or required views fail, say incomplete/failed, not completed.

## 6. Resolve coverage and localization weaknesses

Read the existing coverage evidence carefully. Current modeled visibility is
99.325% of known-free floor, leaving 8.640 m², and 99.885% of safe reachable
floor, leaving about 1.193 m². Full coverage is explicitly UNPROVEN. Do not
round those values to 100%, omit edge floor where people can stand, or equate
finding the default two people with robust warehouse coverage.

Inspect the residual gaps. Refine viewpoints, headings and route order using
fixed warehouse geometry, `/map`, measured usable range and shelf occlusion.
Maintain clearance and reachability. Recompute the actual updated coverage,
annotated map and route evidence. If a detection/profile change is needed to
cover a real area, measure it before changing assumptions. Report unavoidable
or unresolved gaps explicitly; do not relabel them as successful coverage.

Account for actual execution tolerances when interpreting geometric coverage.
A 2D ray model does not prove full-body visibility or recognition. Validate
unknown placements and partial occlusion using camera observations. Keep the
route hardcoded in C++ as requested, while handling runtime obstacles with
Nav2/costmaps, replanning and bounded recovery. Fixed walls/shelves are not a
license to ignore newly blocked floor or additional people.

Observed AMCL drift already caused ~0.590 m person error despite perfect
recognition. Implement defensible localization readiness and loss/recovery
handling from legitimate sensors and map data. Never call the validation-only
truth-seeded helper as hidden production recovery. Treat pose jumps and
relocalization as explicit events: handle pending images, track estimates,
view credit and home pose consistently so incompatible localization epochs
are not blindly averaged. Do not erase difficult evidence to improve metrics.

Assess mission duration. The current route alone requires at least 1040
simulated seconds of settling/dwell and about 285.941 m planned travel before
return, turns and retries. Simplify only with preserved, revalidated coverage;
otherwise allow a realistic sustained run. A short subset is a smoke test.

## 7. Validate progressively and fix observed failures

Start with existing scoped C++/package checks and meaningful state-machine,
view-credit, timing and recovery tests. Run a small real transit/scan/return
smoke test to catch integration mistakes, then complete the FULL mission.
Use real detector outputs, image-time TF and live RViz; do not replace them
with synthetic people during the full mission.

Validate the restored default world, then additional people unknown to the
production algorithm: ordinary new floor, partial shelf occlusion, and a
documented weak-coverage area. Independently record placements for scoring.
Also exercise close people under the required 0.6 m merge rule, temporary
obstacles, navigation failure, stale/missing sensors, unavailable historical
TF, detector loss, clock interruption, cancellation and localization loss.

Use one-to-one estimate/truth association in validation, reporting misses,
extra/duplicate confirmed tracks and horizontal errors. Do not match multiple
estimates to one person to hide false positives. Keep the close-pair merge
limitation honest rather than promising separation the merge rule cannot give.

Fix concrete implementation problems and repeat affected checks. A final
behavior-changing fix needs relevant live revalidation; do not present old
measurements as proof for changed code. Preserve failed-run evidence alongside
later successful results. Restore temporary simulator changes after scenarios.

## 8. Finish launch commands, report, ZIP and demonstration

Provide documented build/start/stop/test commands and convenient VS Code tasks
or a launch entry point for warehouse, detector, mission and RViz. Avoid
duplicate launches and leftover teleop publishers/goals. Clearly distinguish
normal full mission execution from perception-only and validation modes.
Update dependencies, package metadata, CMake/setup files and install rules.

Produce an actual final PDF report of AT MOST TWO PAGES, plus an editable
source if practical. Render and visually inspect it: legible ordinary
formatting, a readable map, no clipped text, no placeholder results. Cover:

1. All assignment inspection answers: image/depth/calibration topics and
   types, resolutions, encodings, frames, intrinsics/pinhole equations,
   optical axes/TF, depth units/no-return values, Nav2 actions/Navigator
   methods, AMCL/map sources and the default validation people positions.
2. Waypoint choice with the actual annotated map and coverage rationale.
3. Detector/model, threshold, processing rate and measured conditional range.
4. A real default FULL-MISSION estimate-versus-truth table with errors and
   observation counts, not only an old favorable stationary trial.
5. At least one actually observed failure and its supported cause/limitations.

Keep detailed experiment records outside the two-page report, with references.
Write a short demo checklist explaining optical axes, pinhole projection,
image-time versus latest TF, depth selection, 0.6 m merging, close-person
limitations, route coverage, AMCL and home return. Provide clear commands.

Create the submission ZIP from the entire actual `/MRTP/CSE180` workspace,
not merely this repository or the two new packages. Preserve all required
workspace source packages/configuration and the final report. Document any
regenerable exclusions; do not silently omit required workspace content.
Place the ZIP outside the archived directory to prevent recursive inclusion.
Do not include credentials or unrelated personal files. Do not commit model
blobs, caches or large raw logs. Document reproducible model/dependency setup
and external MRTP requirements so the extracted workspace can actually build.

Verify ZIP integrity and expected paths, extract to a separate temporary
directory, and build from that extraction with documented dependencies.
Do not treat machine-specific existing `install/` artifacts as proof of
portability. Record artifact filenames, sizes, hashes and verification results.

Follow `AGENTS.md`: commit and push logical completed units of project work
with concise evidence. Preserve history; do not force-push. If authentication
or remote changes block pushing, retain local commits and explain the exact
issue rather than repeatedly overwriting/retrying blindly. Keep generated
submission archives and large artifacts outside normal source commits.

Update ROADMAP.md and SETUP.md to match actual completed behavior. Use parallel
agents for independent bounded work if available; coordinate shared files and
the single simulator so multiple agents never issue competing motion goals.

## 9. FINAL TEST: check every requirement before declaring completion

Implement and RUN a reproducible acceptance suite, for example
`bash scripts/acceptance.sh --full`, with its real implemented command
documented in SETUP.md. A short unit/smoke mode may exist, but must be labeled
separately and cannot stand in for `--full`.

The suite must produce a machine-readable result and a readable per-requirement
matrix with **PASS, FAIL, BLOCKED, or MANUAL/PENDING**, evidence paths, source
commit/configuration identity and scenario IDs. Full mode exits zero only when
every required automated gate passed and evidence exists for required observed
checks such as RViz rendering and PDF layout. Required failures, blocked checks
and pending observations return nonzero. A separate automated-only mode may
report AUTOMATED PASS / OVERALL INCOMPLETE while observations are pending.
Do not automatically certify a student's oral explanation: keep that separate
demo-preparation checklist explicit. No unconditional "all tests passed" message.

Run these groups on the final implementation, not merely on an earlier build:

**A. Build, packaging and environment**

- Build both packages using the documented environment. Run scoped search and
  detector package tests, including existing perception/coverage tests and new
  mission tests. Distinguish old workspace results, skips and new results.
- Check installed executables, launch/config resources, dependencies and
  model availability. Confirm project simulated-time parameters.
- Verify `/map`, actual AMCL pose topic/type/QoS, clock progression,
  map/odom/base/optical TF and the recorded camera contract.

**B. Perception and source-time correctness**

- Check calibrated projection, robust depth, malformed/invalid depth and
  timestamps, unavailable historical TF, stale/out-of-order/duplicate inputs,
  confidence/class filtering and preserved source headers.
- Check two-distinct-image confirmation, the 0.6 m boundary, duplicate boxes,
  stable IDs and marker reset/reconnect behavior.
- During real motion/turning, verify perception remains live and uses
  image-time TF. Check actual throughput/latency and that bounded histories
  accommodate measured delay. Unavailable history must not create fake points.

**C. Scan-credit and mission-state correctness**

- Check success/failure/rejection/cancel/timeout transitions and bounded retries.
- Verify achieved xy and yaw gates, stationary settling/dwell and two fresh
  post-settle source images per required view. Verify empty arrays earn view
  credit but create no person; repeated/transit/old-heading stamps do not count.
- Verify no detector/sensor/clock input cannot silently complete a view, no
  unreachable goal can silently complete a route, and no failed home return
  can produce a successful mission-complete result.

**D. Actual full default-world search**

- Restore default people/obstacles and a legitimate initial localization.
  Begin with fresh tracks/markers and no leftover teleop or active test goals.
- Record start map xy/yaw before movement. Run the entire final route and all
  required scans, including real transits, using the real detector.
- Check every required waypoint/view against execution evidence. Log missed
  views and actual coverage. Planner success is not execution proof.
- Find both default people once each: one-to-one horizontal map errors at most
  0.5 m, at least two distinct-image observations per confirmed track, and no
  extra/spurious confirmed tracks in this default scenario. Default truth is
  used only by the independent scorer; the mission has no count target.
- Return to the recorded start position/orientation within tolerances declared
  before running; print the actual xy/yaw errors and action result.
- Verify stopped motion and final list of IDs/coordinates/counts after
  legitimate completion, with bounded delayed-image finalization.
- Record wall and simulated duration. Allow enough time for the full route;
  never rename a short route or synthetic test a complete warehouse search.

**E. Unknown people, coverage and environmental variations**

- Repeat scored searches with added people not known to production, including
  partial occlusion and a previously weak-coverage pocket. Record detections,
  one-to-one matches, errors, misses, duplicates and false positives.
- Lock scenario definitions and pass criteria BEFORE running them. Independently
  chosen, visible test people in reachable coverage must each be confirmed once,
  with horizontal error at most 0.5 m and no extra confirmed tracks. Define the
  partial-occlusion conditions explicitly. Fully unobservable and close-pair
  cases are separate limitation diagnostics, not replacements for required
  added-person success cases. Retain failures; do not relabel a failed required
  scenario as diagnostic after seeing its results.
- Exercise a second legitimate starting pose to catch hardcoded-home logic.
- Place a temporary obstacle across a planned transit. Verify obstacle
  avoidance/replanning or bounded explicit failure; remove it and test recovery.
- Evaluate a close pair under 0.6 m and report the observed merge limitation.
- Recompute final geometric coverage using valid measured assumptions. A
  nonzero unexplained reachable/open-area gap cannot receive full-coverage
  PASS. Preserve explicit partial/failed coverage status until it is resolved;
  default-world person success alone cannot override it.

**F. Failure handling and clean shutdown**

- Exercise unavailable goals, detector/depth/TF loss, clock stall and
  localization loss/discontinuity. Verify bounded safe recovery or clear
  incomplete/failure status with no false success or stale-motion command.
- Verify cancellation/Ctrl+C, no competing goals or double-executor errors,
  owned-process cleanup and repeatable startup. Restore test environment changes.
- Keep known limitation diagnostics separate from required success gates;
  documenting a limitation does not turn a missed required result into PASS.

**G. Report, archive and observed demonstration**

- Check the actual report PDF has no more than two pages and every required
  section, measured full-mission table and final annotated map. Render and
  visually inspect the pages for readability and clipping.
- Verify the actual submission ZIP contains the complete required workspace
  source/configuration and report, passes integrity checks, and builds after
  separate extraction using the documented dependencies.
- Observe actual RViz map/localization/confirmed markers and Gazebo motion.
  Automated numeric checks do not prove a GUI was rendered. Keep explanatory
  student demo items marked manual until observed; provide their checklist.

If any required gate fails, diagnose it, implement a focused correction, rerun
the affected checks and the complete gate when mission behavior changed.
Continue until the required gates pass or an actual external blocker remains.
Do not loosen the 0.5 m scoring, replace image-time TF, use truth in production,
skip difficult views, or hide failures to make the test green.

End by reporting the final test command and exit/result, requirement matrix,
actual person/error/count table, missed views and coverage, home errors,
remaining limitations/manual checks, report and ZIP locations/hashes, and
commit/push status. Say "complete" only to the extent supported by that
evidence. Do not upload to the course submission system on my behalf.
