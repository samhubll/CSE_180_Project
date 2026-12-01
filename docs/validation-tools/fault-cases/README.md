# Portable live fault candidates — all cases UNRUN

These repository candidates require root review before execution. Every live case
in this directory is **UNRUN**. Only Bash/Ruby syntax has been checked; syntax
is not handling acceptance. No ROS/Gazebo commands, motion, signal injection,
project build or Git operation ran while preparing this portable unit.
Nothing writes acceptance-evidence records. See [STATUS.md](STATUS.md).

Files:

- `common.bash`: portable environment loading and read-only AMCL profile capture.
- [F4-README.md](F4-README.md): separate historical-TF and missing-chain candidates.
- `own-detector.sh`: owns one persistent real detector in its own session.
- `run-case.sh`: runs one fresh fault case, independent observations and an
  ordinary one-stop scan/return recovery. It never starts an owned detector.
- `helpers.rb`: process identity guards, observed event waits, post-result raw
  odometry checks and a review-only evidence assessment. It contains no ROS API.

Each Bash runner derives the repository root from its own location and sources
`scripts/ros-env.bash`; no cached environment is required. The C++ tool build
directory is `${CSE180_VALIDATION_TOOLS_DIR:-/tmp/cse180-validation-tools}`.
Helpers resolve beside the runner. The real Python detector stays separately
owned. All nodes receive
`use_sim_time:=true`. Missing binaries or source/build identity mismatch stop
before the mission. The simulation must already be running, unpaused, legitimately
localized and under this root's sole ownership. Stop competing search/teleop/
validation goals before execution. These scripts do not reset robot/person truth.

## Standalone C++ prerequisites

Build the diagnostic targets using the commands in the parent validation-tools
README. No candidate builds production or diagnostics automatically. Set
`CSE180_VALIDATION_TOOLS_DIR` to an absolute existing build directory when using
a nondefault location; exported values are shared by every runner.

## Review and launch the persistent detector once

Use NEW directories. The owner refuses an existing detector and remains running
across cases. It first records its exact PID/start-time/argv and later resumes
that same process before termination, avoiding shutdown of a STOPped detector.
The case script verifies an actual PERFORMANCE row at .5 confidence/CPU1/640/
2Hz before launching search, and explicitly passes .5 to search.

```bash
# A separate owned tmux terminal; do not close it during fault cases.
bash docs/validation-tools/fault-cases/own-detector.sh \
  --acknowledge-gazebo-validation /tmp/cse180-fault-runs/detector-owner-01
```

Wait for actual inference in its `detector.log` before starting a case. Keep the
owner directory and source context; restart the owner if implementation identity
changes. Do not edit these scripts/binaries while any case is executing.

## Run one reviewed case at a time

Arguments are PROFILE, NEW_CASE_DIRECTORY, PERSISTENT_DETECTOR_DIRECTORY,
optional zero-based compiled-route start index, and the explicit depth bridge
PID for F3. The start index is validation-only; it does not alter production
waypoints or use person truth. Defaults: index0 for F1/F2/F3/F6; index1 for
F5/F7 so the usual first-to-second transit has time for an active-action test.
If the actual starting pose already coincides with that goal, choose another
reviewed compiled-route index BEFORE the run. Never reinterpret a completed
goal as the intended active cancelled goal.

```bash
bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F1 \
  /tmp/cse180-fault-runs/unreachable-01 /tmp/cse180-fault-runs/detector-owner-01

bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F2 \
  /tmp/cse180-fault-runs/detector-01 /tmp/cse180-fault-runs/detector-owner-01 0

# Supply the reviewed CURRENT PID of precisely this command:
# /opt/ros/jazzy/lib/ros_gz_image/image_bridge /rgbd_camera/depth_image ...
# The helper requires the exact depth argument and verifies PID start-time/argv.
bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F3 \
  /tmp/cse180-fault-runs/depth-01 /tmp/cse180-fault-runs/detector-owner-01 0 DEPTH_PID

bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F5 \
  /tmp/cse180-fault-runs/clock-01 /tmp/cse180-fault-runs/detector-owner-01 1

bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F6 \
  /tmp/cse180-fault-runs/localization-01 /tmp/cse180-fault-runs/detector-owner-01 0

bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F7-service \
  /tmp/cse180-fault-runs/service-cancel-01 /tmp/cse180-fault-runs/detector-owner-01 1

# A separate NEW mission and actual SIGINT against its owned search PID.
bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F7-sigint \
  /tmp/cse180-fault-runs/sigint-01 /tmp/cse180-fault-runs/detector-owner-01 1
```

F3's placeholder PID is intentionally not filled from a historical process.
Inspect the actual PID/argv and ownership before running it. No wildcard kill
or suspension of all camera/bridge nodes is used.

## Conditions fixed before each mission

Each exclusive new directory receives `manifest.json` BEFORE search starts.
Before starting observers or search, each case performs a bounded read-only
`ros2 param dump /amcl`. It saves the raw YAML, stderr, actual exit status,
SHA and selected actual motion-model/frame parameters in `amcl-before.json`.
Parameters are never changed. A failed query remains `UNAVAILABLE_OR_INVALID`
and must be resolved or explicitly scoped during review; no defaults are invented.
The primary observer is armed before the action and must receive a real clock.
A source-history collector starts before search and remains independent.

| Profile | Actual observed onset prerequisite | Injection | Declared primary goal terminal / mission status |
| --- | --- | --- | --- |
| F1 | Home plus action_started for the exact smoke-only outside-map goal | Acknowledged override `[1000,1000,0]`, navigation timeout10wallsec/two attempts | navigate ABORTED / failed |
| F2 | First view settling/collecting, no completed view, first navigate observed EXECUTING then result | STOP the exact persistent detector, verify kernel stateT | navigate SUCCEEDED / failed |
| F3 | Same actual first-view prerequisite | STOP only the exact depth image_bridge PID, verify kernel stateT | navigate SUCCEEDED / failed |
| F5 | First actual newly EXECUTING navigate and active traveling state | Acknowledged Gazebo pause; hold6wallsec; acknowledged unpause | navigate CANCELED / failed |
| F6 | Actual first-view prerequisite/home recorded | Existing C++ uncertainty fixture, legitimate AMCL publisher/GID, covariance100 for2wallsec | navigate SUCCEEDED / failed |
| F7-service | Actual newly EXECUTING navigate and active traveling state | Existing bounded C++ `/search/cancel` client | navigate CANCELED / cancelled |
| F7-sigint | Same actual active-navigation prerequisite | SIGINT to the verified owned search PID | navigate CANCELED / cancelled |

F2/F3/F6 are active-view tests: their selected first navigation legitimately
succeeded BEFORE the interruption. Any later executing spin/navigation still
must have an observed terminal state in the primary raw status records.
F5/F7 specifically require cancellation of an executing selected navigation.

The fault profile uses readiness90wallsec, navigation60wallsec (F1:10),
spin30wallsec, view20wallsec and two attempts. Normal 3wallsec clock watchdog,
source freshness and final mission gates are unchanged. These shorter action
limits are declared failure-test parameters, not a full-mission performance
measurement. A condition timeout or early unrelated mission failure is retained
as setup/inconclusive failure; no fault is silently injected later.

## Actual stopped data before primary SIGINT

The primary C++ observer does not expose live odometry while running. A fixed
wall sleep therefore cannot prove3simseconds stopped BEFORE finalizing it.
After actual mission JSON is present:

1. Stop the diagnostic history collector with TERM, preserving partial data
   BEFORE resuming STOPped detector/depth. Its interrupted overall PASS remains
   false; only its raw source/counter/rejection records are diagnostic evidence.
2. Restore only the specific process/world fault attempted by this case.
3. Start a SECOND readonly C++ stop collector AFTER the mission result; let it
   finish naturally after10wallseconds, or one bounded30wallsecond retry.
4. Keep that second collector's overall UNVERIFIED status. It saw no new
   expected action/mission terminal; it is never relabeled as a goal PASS.
5. Check its actual raw post-result odometry: advancing source clock, correct
   odom/base frames, finite values, speeds<=.02m/s and .03rad/s, source gaps<=.3s,
   source age<=.5s, a final continuous zero window>=3simseconds and recent final
   receipt. Save `zero-proof-*.json` and the original raw collector result.
6. ONLY after this actual proof succeeds, SIGINT the primary observer. Its own
   stricter goal transition, matching mission identity/result, fresh zero
   odometry and zero-command-near-terminal checks determine its actual exit.
7. End all post-terminal collectors before the ordinary recovery mission moves.

A failed zero guard does not trigger an alleged passing primary finalization.
On aborted setup, TERM may finalize missing proof as UNVERIFIED/FAIL; the case
is marked `ORCHESTRATION_INCOMPLETE.txt`, not certified. No fallback latest TF,
pose seed, synthetic detections or fabricated stopped interval is supplied.

## Restoration, assessment and limitations

Every signal/pause onset, acknowledgement and removal records UTC+monotonic
wall time, actual last mission event/source timestamp and PID provenance.
Exit traps resume only PIDs actually targeted by this case, with PID start-time
checks; they unpause only after this case attempted a pause. Restoration comes
before mission cancellation. A stuck owned search produces
`NEEDS_ROOT_INTERVENTION.txt`; absence of a process/result never proves Nav2
cancelled its goal. Root must resolve such a case rather than accepting it.

The persistent detector stays running; the mission never owns or terminates it.
The actual C++ fault publisher releases itself; an ordinary one-stop eight-view
scan/return then checks repeatable startup, restored streams and legitimate home
return. Its source identity and actual result must agree. No recovery movement
occurs while a post-fault stop collector is still observing the old mission.

`assessment.json` contains strict individual checks and either
`READY_FOR_ROOT_REVIEW` or `INCOMPLETE_OR_CONTRADICTED`; neither is an acceptance
PASS. It records missing/contradictory observation honestly. Root must review
all raw evidence and register actual acceptance separately.

Important review cases:

- F1 can legitimately REJECT without ever EXECUTING, or time out/cancel instead
  of aborting. The predeclared ABORTED observer then remains UNVERIFIED/FAIL;
  it is not silently relabeled. Preserve worker rejection/timeout evidence and
  fresh zero proof for explicit root review or a newly declared separate run.
- F2/F3 require no first-view credit under the deliberately early onset. A late
  legitimate delayed image may explain a stricter fixture failure; inspect its
  actual source stamp rather than calling it false credit automatically.
- F3 source history must show new RGB with a stale depth timestamp and actual
  source-tagged depth-match rejection. If this is missing, the case is incomplete.
- Empty fault views do not prove positive-person stale-depth localization. Any
  unexercised positive-input subcase remains pending, even if view stopping works.
- F6 uncertainty does not exercise a relocalization jump or epoch-discontinuity
  case; that independent requirement remains pending.
- F4 historical TF, temporary obstacles, close people, complete scenarios and
  final acceptance are intentionally outside this candidate unit.
- These files were prepared without live execution. Their restoration paths,
  observer QoS and action timing still require actual root-controlled testing.
