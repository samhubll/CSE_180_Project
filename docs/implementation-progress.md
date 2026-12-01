# Implementation and retained integration failures

Status at the December 1, 2026 documentation update, **before final runtime
acceptance**. The mission implementation is present; a complete default-world
search, scored unknown placements, verified home return, final PDF layout and
submission ZIP/extracted build have not yet been certified. The report has an
editable source, not a completed report-acceptance result.

## Implemented behavior

The default `search`/`mission_mode=perception` remains stationary. Explicit
`full` mode executes the compiled 73-stop route with eight headings per stop
(584 required views); `smoke` uses an explicitly labeled subset. The C++
controller records its actual localized home before movement, supervises a
separate MRTP Navigator process per action, checks actual action/arrival
outcomes, validates source-time stationary scan evidence, drains eligible
delayed observations, returns to recorded xy/yaw and waits for stopped cleanup
before a successful result. Rejected, aborted, cancelled and timed-out goals
remain distinct; no person count is a stopping condition.

Perception retains its bounded depth history, robust central median/support,
calibrated projection, image-time TF, 0.6 m merging, two-distinct-image
confirmation and stable-ID markers. Empty arrays have a separate validated
processed-image path. A late transit/previous-heading image cannot earn
stationary view credit. Readiness uses legitimate `/map`, parameterized
`/amcl_pose`, odometry, live streams, map/odom/base/optical TF, Nav2 servers
and a laser/map consistency diagnostic. There is no production Gazebo truth
lookup, truth initialization, entity-count target or truth-based recovery.

See [mission-validation.md](mission-validation.md) for thresholds,
[failure-test-protocol.md](failure-test-protocol.md) for predeclared injections,
[coverage-plan.md](coverage-plan.md) for geometry and execution sensitivity,
and [SETUP.md](../SETUP.md) for actual commands.

## Failed integration attempts are retained

The first three attempts below were **one-stop smoke subsets**, not full
searches. Each finished **zero of eight required views**, before recording a
successful mission start/return. Durations come from actual result JSON.
These older results cannot certify later changed code.

| Run | Actual terminal result/reason | Wall duration | Observed cause and focused correction |
| --- | --- | ---: | --- |
| `smoke-integration1` | `failed`, `readiness_timeout_finite_fresh_amcl_and_covariance` | 90.031798 s | Strict nonnegative diagonal covariance rejected native AMCL roundoff. The observed xy values included about -1.15e-13 and -2.97e-11. Accept down to -1e-9 while rejecting substantive negative, nonfinite or high covariance. |
| `smoke-quality2` | `failed`, `readiness_timeout_progressing_sim_clock` | 95.076560 s | `/clock` stayed zero and no camera/depth/detection stream arrived after the display/course world shutdown. Keep the clock requirement; run RViz independently so GUI exit cannot terminate the mission's world. |
| `smoke-quality3` | `failed`, `readiness_timeout_scan_map_localization_consistency` | 92.084070 s | Repeated scans had 113 finite hits, 61 known hits, median 0.060 m and p90 0.090 m; absolute support was sufficient but a known-hit-fraction gate falsely blocked readiness. Remove that fraction gate, retain unknown-hit diagnostics and at least 40 known finite hits with median ≤0.20 m/p90 ≤0.50 m. |

Raw result, log and adjacent event files are:

- `setup-logs/final/smoke-integration1.json` and `.log`.
- `setup-logs/final/smoke-quality2.json`, `.log` and `smoke-quality2-environment.json`.
- `setup-logs/final/smoke-quality3.json` and `.log`.

The first result predates the embedded `source_identity` field and is not
source-identified final evidence. The latter two record the older identity
`deae8ed96922722f577da0256c0969810a5afe17dc6e095166285d0e7853ab21`.
Failed runs remain evidence of their actual conditions; they must not be
relabeled as passed checks for the final implementation. The focused
corrections need relevant new live validation, followed by the complete
required gate when mission behavior changed.

The laser-map diagnostic does not establish truth accuracy. Many rays can hit
unknown/out-of-map cells, which have no scored occupied-cell residual; a large
fraction alone is not evidence of a bad pose. Conversely, small residuals and
small AMCL covariance do not eliminate drift or false localization matches.
Independent person scoring still requires one-to-one horizontal errors at
most 0.5 m, with misses/extras retained.

### First motion-bearing smoke attempt: `smoke-navigation4`

`setup-logs/final/smoke-navigation4.json` and `.log`, adjacent action/event
files and `.exit` retain a later **failed** one-stop smoke run. Its identity
is `158c8ed74e564415e138e76b8d0063e4bd7f49eafbd845cd7ec44a4ae69636b4`.
It recorded actual localized home, completed one MRTP transit and two MRTP
spins with successful action replies and verified arrivals, then failed with
`current_and_image_time_tf` while collecting heading 2. The process exited 1
after **46.701511 wall seconds / 33.969 simulated seconds**. Only **2/8 views**
were credited; headings 2–7 remain incomplete.

The first two credited views retained four and three distinct source stamps,
respectively. Their stationary dwell after settling was 2.002 and 2.017
simulated seconds; every recorded image pose had zero linear/angular speed.
The seven matching `PERFORMANCE` records in
`setup-logs/final/detector-final-live.log` all report `detection_count:0`.
This is actual empty-array view evidence, not a person-localization or
recognition-success result. The first transit's verified xy/yaw errors were
0.049384 m / 0.060288 rad. The two verified spin arrivals remained within the
declared xy/yaw gates. These are localized arrival checks, not independent
ground-truth accuracy measurements.

The result reports `stopped:true` and all three cleanup flags true
(`cancellation_responses_received`, `nav2_parameters_restored`,
`worker_reaped`). Return is explicitly `unverified`, with sentinel errors
-1; the run did not return home or complete the route. The native after-state
is retained in `setup-logs/final/after-smoke-navigation4-world.json`.

### Focused changes requiring a fresh live repeat

The current controller obtains a control pose at the newest common fresh TF
and odometry timestamp, bounded to 0.3 simulated seconds old, instead of
requesting a fixed `now - 0.1 s` control sample. The smoke failure establishes
the observed TF/readiness rejection; it does not by itself isolate every
timing cause. Person projection and scan-image poses still require TF at the
exact source-image timestamp and bracketing odometry within 0.15 seconds on
each side. The control-pose change does not authorize latest-TF person
localization.

The current perception integration also checks the registered calibration /
depth-layout contract during readiness and before processed-view credit.
Empty processed arrays use their own bounded queue, preserving the baseline
person-localization queue. An all-no-return depth image can have valid layout
without supplying a valid person depth; the focused C++ check
`Depth.LayoutValidityIsSeparateFromPersonDepthSupport` preserves that
distinction. Mission observations begin at the actual recorded-home epoch;
older source images cannot seed the mission's person estimates. These source
changes require a new build and live smoke/transit/turn/return evidence before
the full scenarios. The failed `smoke-navigation4` record is not a pass for
the revised configuration.

### Two-stop repeat: retained scan-consistency failure

`/MRTP/CSE180/setup-logs/final/smoke-navigation5.json` is a failed two-stop
repeat, not a complete mission. `project.sh` enters the workspace, so its
relative output argument resolved there rather than inside the repository.
Identity: `ce6ae82db40bec338be1c027c56527488fceb1d3018b4f5004d642d262ae649e`.
The documented Release build exited 0, followed by fresh scoped results:
search 101 reported checks, zero failures/errors; detector three reported
checks, zero failures/errors and one existing copyright skip.

The run credited **4/16 views** and stopped after **61.585385 wall seconds /
38.841 simulated seconds** with `scan_map_localization_consistency`.
One transit and five spins returned successful action results; the second
spin at heading 1 was a bounded correction after its achieved heading missed
the gate. Home was recorded from localization, but return was unverified.
Stopped motion and all three cleanup flags were true. The preceding quality
sample had 100 known hits and median/p90 residuals 0.030/0.120 m; the sample
after failure had 97 hits and 0.030/0.060 m. These samples do not establish
truth accuracy. The intervening source-time freshness failure is retained.

Inspection found that the scan callback discarded a scan whenever its exact
source-time TF was not yet available. The focused correction queues a bounded
history for retry, retaining exact-time TF, the two-second freshness limit and
existing residual thresholds. Its effect requires a fresh live repeat; this
failure is not evidence that the correction passed.

The independent 181.002014-wall-second probe passed its live contract/motion
checks: 261 distinct processed arrays, 1.962249 simulated-source Hz / 1.441973
wall Hz, with median/p95/maximum arrival ages 0.303/0.357/0.648 simulated
seconds. It retained six warmup sources outside its new history separately.
This southern-aisle run had empty detection arrays; these measurements verify
processed-image timing, not positive-person localization accuracy. Probe:
`setup-logs/final/smoke-navigation5-environment.json`.

The Windows-mounted workspace uses 9p. After the build and tests finished,
the regenerable build cache was copied to `/tmp/cse180-build-cache-dec01`
and `/MRTP/CSE180/build` linked to it. Its original cache remains at
`/MRTP/CSE180-build-cache-backup-dec01`, outside the workspace. Sources,
installed nodes and documented build command remain in their original paths.
Subsequent runtime evidence uses explicit absolute paths on Linux storage;
raw results are copied back after a run. This cache change is not extracted-
workspace portability evidence.

## Display/process correction

Hot-loading the project configuration crashed the included RViz display during
integration. The course launch's display-exit coupling shut down the world;
the later smoke attempt correctly refused to move without a progressing
simulation clock. New `project.sh warehouse` launches with `use_rviz:=False`
and starts no project RViz itself. `project.sh rviz` starts the display as a
separate process with the desired configuration already loaded.

The current desktop is persistent Xvfb `:2`; tmux sessions own the display,
window manager, VNC/noVNC, warehouse, detector and separate RViz. The HTTP
endpoint returned 200; the motion-bearing smoke run above establishes its
limited actual Gazebo transit/turn evidence. Final RViz rendering and the
complete mission demonstration remain observed acceptance items. Reusing the
existing launch and auditing process
ownership prevents competing publishers, goals or accidental simulator exits.
These environment changes preserve real sensor/time checks rather than
substituting wall time or synthetic person outputs.

## Range/coverage update and remaining acceptance

The [near-range record](near-range-validation.md) preserves 13 trials/130
distinct source images. Nine post-cleanup repeated frontal/side/rear trials
had 90/90 recognition and actual accurate localizations. Four supplementary
trials ran with an older stationary search process and keep that warning;
they are not single-publisher/marker evidence. Slight top-of-head cropping,
correlated static imagery, on-axis scope and the original 2.058 m failures
remain explicit.

The refined fixed-map route uses radial 2.7–8 m plus a separate minimum usable
optical depth of 2.611 m. At exact planned poses it sees all native safe-floor
cell centers and 99.7531% of all known-free floor, retaining 3.1608 m² of
edge-floor gaps. The earlier 70-stop model lost 0.3150 m² of coarse safe-floor
coverage in one allowed perturbation. The 72-stop refinement retains a fixed
waypoint/heading witness across 27 individual pose/yaw probes for every coarse
safe target. These finite checks are not a full-coverage or recognition
guarantee. Current-route execution, actual-view replay and unknown
placements still need their own observed evidence.

The strict final acceptance command must remain nonzero while any required
full mission, scoring, failure handling, GUI/PDF observation or extracted
workspace build is failing, blocked or pending. The final source freeze,
Release build, scoped tests and subsequent runtime checks are in progress.
No milestone 4–6 acceptance box is checked by implementation alone.

## Resumed validation after the saved pause

The user resumed work at 10:02 UTC on December 1. Git was clean at pushed
checkpoint `b28557c`. The old Gazebo server had exited with signal 11; its
retained stack ends in the physics plugin's `UpdateModelPose`. That stack
does not isolate the cause. The owned course launch and its remaining Nav2/
bridge/GUI processes were stopped, then restarted normally with the configured
launch localization and no truth-seeded pose repair. A fresh native snapshot
verified the original people and no added validation people.

The fresh build of identity `e3301be...` passed, followed by 107 reported search
checks with zero failures/errors and three detector checks with zero failures/
errors and one existing skip. The attempted smoke launch then failed **before
starting search or commanding motion**: repeated ten-second ROS CLI parameter
queries returned no `cpu_threads` value. The detector's real inference records
reported one requested/actual CPU thread, confidence 0.5, 640 input size,
CPU/FP32 tensor `[1,3,480,640]`, and Ultralytics 8.3.228. This was a transport/
startup preflight failure, not successful mission evidence.

The wrapper now requests one typed YAML parameter snapshot with a bounded
45-second CLI deadline and at most two attempts. It still requires the measured
settings, additionally verifies the measured weights hash, saves the snapshot/
profile, and refuses any preexisting result sidecar so failed launches survive.
Bash syntax and synthetic expected/empty/wrong-confidence/missing-model parser
checks passed. Wrapper identity is now
`06f60a95313e204ba03b90fda3424fc85b807db677f8cd44eb0dc4e7603583b0`;
the C++ perception/mission/coverage sources are unchanged. Its fresh documented
build passed; fresh acceptance/package checks and a new live smoke are pending.

Resumed raw evidence is under `/tmp/cse180-validation/20261201-resume-01/`
and `20261201-resume-02/`. The first companion probe correctly failed because
search never started and no motion was observed. It is not a B3 PASS. The
Gazebo GUI was minimized during background checks to reduce software-rendering
load; it must be restored for the actual motion/marker observation. RViz stays
open. No full mission, report or archive acceptance follows from these records.

## Successful recovery smoke and first full run

After the retained 0/16 covariance failure and 5/16 fresh-residual failure,
bounded localization recovery was implemented without changing the strict
0.25/0.12 covariance or 0.20/0.50 m residual limits. Recovery cancels/stops,
fences uncertain-time images, requests ordinary no-motion scan updates, and
resumes the same target only after three healthy source updates spanning at
least one simulated second. Attempts, requests and wall time remain bounded;
home and valid prior tracks remain in their localization epoch.

Source identity `b02204d12bfae71e4f7d83f0a2a7b171666c04ed9bb669c80c9d586507a80ec6`
built successfully. Fresh scoped results were 125 reported search checks with
zero failures/errors/skips and three detector checks with zero failures/errors
and one existing skip; the pure mission suite contains 37 tests.

The real two-stop smoke completed **16/16 views**, including the second stop's
0.05 m gate, and returned to its actual recorded home with **0.048699 m xy /
0.079117 rad yaw error**. Motion was stopped and cancellation acknowledgements,
worker reaping and original Nav2 parameter restoration were verified. Actual
duration was **182.351381 wall / 160.812 simulated seconds**. Its three stopped
recoveries took 3.247, 3.400 and 4.703 wall seconds: two scan-residual triggers
and one covariance trigger, including recovery during home return.

An independent offline replay checked all 60 distinct credited image poses,
unique stamps, per-view xy/yaw/velocity gates and source-time dwell (minimum
2.002 simulated seconds). The numerical summary and raw result hash are in
`docs/data/smoke-recovery-20261201.json`; raw evidence remains under
`/tmp/cse180-validation/20261201-recovery-02/`. This southern-aisle subset had
no confirmed people and is not default-world accuracy or full-route acceptance.

At 19:32 UTC the first full 72-stop / 576-view run started under
`/tmp/cse180-validation/20261201-default-01/`. Its independent native fixture
check found only the original validation people. All 72 read-only Nav2 planning
legs passed with zero planned endpoint error; that is planning evidence only.
The run failed safely after **5/576 views**, with 571 views uncompleted. Its
fresh supported scan had median **0.060000 m**, p90 **1.440366 m**, and support
92. This exceeded the previous 1.0 m recovery-entry tail cap, so no stopped
localization recovery was attempted. No people were confirmed in this short
southern subset; the independent full-mission scorer correctly failed. Worker
reaping, cancellation responses, original Nav2 parameters and stopped motion
were verified. See `docs/data/default-full-failure-20261201.json`; the raw
result and failed score are retained under the run directory above.

The next correction permits a bounded **stopped recovery attempt** for p90
tails up to the distance diagnostic's existing 3.0 m clipping domain, provided
the median remains at most 0.50 m and the source is fresh and supported. It
does not change strict readiness/resumption (median 0.20 m, p90 0.50 m), person
scoring, source-time localization, recovery budgets or epoch checks. Regression
checks include the actual failed residuals, the diagnostic-domain boundary and
the rejection immediately above it. Source identity
`d392979e31725a644495bbc80b0d830c881a4b77953b3be3d12d721ef65d6b40`
built successfully with the documented command. Fresh package checks reported
125 search tests with zero errors/failures/skips and three detector tests with
zero errors/failures and one existing skip. The new two-stop live smoke under
`/tmp/cse180-validation/20261201-recovery-03/` then failed **5/16 views**:
one Navigator worker received no simulated clock within its ten-second startup
deadline, despite the parent retaining a progressing clock and live sensors.
It sent no action (`accepted:false`); prior localization recovery had already
consumed the first attempt. The parent failed explicitly and verified stopped
motion/cleanup. This is a new startup failure, not a passing live revalidation;
see `docs/data/smoke-clock-failure-20261201.json`. Its cause remains under
investigation. The scheduled full default-02 retry correctly did not start.

Twenty independent fresh-process Navigator startup diagnostics reproduced no
zero-clock failures (maximum first-positive time 2.950107 wall seconds). Ten
fresh-process comparisons with one persistent startup executor also had no
zero-clock failures (maximum 2.669884 wall seconds). Both use the actual MRTP
constructor with explicit clock subscriptions and a control node, and send
no goals or pose messages. They do not establish the earlier failure's root
cause or action reliability. Source, reproducible commands and individual raw
result hashes are retained under `docs/validation-tools/` and
`docs/data/clock-startup-{baseline,persistent}-20261201.json`.

The worker now keeps one startup executor, removes it before MRTP's internal
spins, requires an active ROS clock with two advancing samples and no rewind,
and records startup timing/clock/publisher diagnostics on success or failure.
Its ten-second deadline remains. The probe's signal handler now keeps the ROS
context alive for partial JSON finalization and marks interrupted collection
incomplete/nonpassing. These are observability/startup corrections, not proof
that the intermittent clock failure is repaired. The new shared residual cap
also keeps scan-policy defaults and recovery configuration consistent. An
unused navigation-library dependency was removed from the parent search
target; the isolated worker still uses actual MRTP Navigator.

The geometry-only route is now 73 stops / 584 views, adding a viewpoint for
the audited feasible map-boundary pocket. Current source identity
`8a361b6824941bf60238fd41a7ef937a637ee0afc7dcbcd13b63fc507a35e693`
built successfully under `/tmp/cse180-validation/20261201-recovery-04/`.
Fresh scoped search results were 125 tests, zero errors and **one failure**:
the worker's JSON initializer had a one-line formatting divergence. Detector
results were three tests, zero errors/failures and one existing skip. The live
smoke/full runners did not start after this failed package gate. The formatting
was corrected before the next build.

Actual SIGINT/SIGTERM probe tests both preserved nonzero RGB/clock samples,
saved complete partial JSON, exited 1 and marked collection incomplete and
`pass:false`. A separate three-second ordinary capture correctly reported
collection complete; its unrelated camera/detector contract gates remained
nonpassing. See `docs/data/probe-signal-checks-20261201.json` for the actual
durations, sample counts and hashes. No A4/B3 PASS is inferred.

The new viewpoint's xy gate was tightened to 0.03 m after an independent
continuous camera-fan/target-cell audit supported that smaller tolerance.
Generic known-free map gaps remain 3.1581 m²; source-body geometry and actual
recognition remain separate evidence. Build identity now comes from a tiny
generated translation unit: the runtime equality guard remains, while future
identity-only changes avoid recompiling both ROS-heavy parent source files.
Source identity `c0c5da3c2429441aba9e82250e2940f5930230a383aeacf5fe3d4bf0a43b3777`
is building under `/tmp/cse180-validation/20261201-recovery-05/`. Fresh checks,
live smoke and the full default-04 run are pending.

The independent 90-second probe retained 105 matched RGB/depth/image-time-TF
arrays, zero malformed inputs/box-header errors, 1.9623 source-span Hz and
0.300 s median / 0.372 s p95 / 0.417 s maximum simulated arrival age. It also
recorded two missing-depth and one missing-RGB history rejections, and ended
after the failed mission's detector stopped. Its overall A4/B3 checks failed;
the valid samples are timing measurements only, not a contract PASS.

The seven retained build/unit acceptance records in `docs/acceptance-evidence/`
describe the earlier `06f60a9...` source identity. They are preserved history;
the evaluator must mark them stale for the changed source, rather than use
them to certify the current build. The final full suite must regenerate these
records. The default-01 probe was interrupted after its mission had failed;
its ROS context shut down before JSON finalization. The raw interruption log
is retained, and that probe supplies no completed A4/B3 result.

## User-requested pause at 20:59 UTC

The current build/source identity is
`b349b1e1c8e814e0d0e31cbf1564e64a222473eaea982542f4411a833f6d69ba`.
The prescribed build and fresh scoped checks passed: 127 search checks with
zero failures/errors/skips, three detector checks with zero failures/errors
and one existing skip. The latest smoke was cancelled at the user's request
after 8/16 views; it is not a completed validation. Independent stopped-motion
capture and Gazebo pause were completed, with queued full runs disabled.

Recent transport, pose-correction and failed-home evidence is recorded in
`navigation-startup-validation.md`. The last completed smoke had 16/16 views
but failed yaw return at 0.118516 rad against 0.10 rad. The new home/acceptance
changes remain unverified through a complete live return. The actual full
mission, required scenarios/faults, final PDF, extracted workspace archive and
full acceptance remain pending. See `pause-handoff-20261201-2059.md` for the
stopped state and precise resume steps. No new roadmap acceptance was checked.

## Resumed validation: 15/16 views, source-time contract observed

The resumed two-stop smoke under
`/tmp/cse180-validation/20261201-recovery-10/smoke/` used source identity
`b349b1e1c8e814e0d0e31cbf1564e64a222473eaea982542f4411a833f6d69ba`.
It failed **15/16 views** with `view_pose_correction_attempts_exhausted` at
waypoint 2 / heading 7. A correction at 0.050951 m xy error succeeded and
arrival passed at 0.034312 m, but position again crossed the unchanged 0.05 m
gate during settling; the next correction request at 0.050065 m exhausted the
two-attempt budget. The logs establish loss of the localized position gate,
without isolating physical movement versus localization-estimate change.

All 18 worker actions reported success with advancing simulated clock. Actual
duration was **337.755255 wall / 288.180 simulated seconds**. The mission
reported stopped motion, cancellation acknowledgements, worker reaping and
original Nav2 parameter restoration. Independent shutdown acceptance remains
pending. The 15 credited records passed an offline check of all 53 distinct
source-image pose/speed/time gates, with minimum source-time dwell 2.002 s.
The final view received no credit; home return was not reached, and its
negative error sentinels are not measurements. The failed result and raw
hashes are retained in
[`smoke-settled-position-failure-20261201.json`](data/smoke-settled-position-failure-20261201.json).
The actual raw directory is also preserved under ignored
`setup-logs/final/20261201-recovery-10/`, with mirror hashes checked against
the original `/tmp/` evidence.

An independent 90.009205-wall-second C++ collection during this run reported
**A4/B3 contract PASS** for `b349...`: all 142 eligible processed arrays
matched RGB, depth and exact image-time TF, including 54 moving and 88
stationary source poses. Two earlier source arrays were explicitly excluded
by its predeclared 0.5-simulated-second warmup floor; their raw history/TF
decisions are preserved. Measured source-span rate was 2.000 Hz and simulated
arrival age 0.291 s median / 0.321 s p95 / 0.360 s maximum. Every eligible
array was empty, so this provides no positive-person, confirmation, stable
nonempty-marker or accuracy acceptance. The
[`source-time-contract-20261201.json`](data/source-time-contract-20261201.json)
records the independent collector source hash separately from its production
context, actual parameters, matching counts and raw evidence hashes.

The next behavior change tightens Nav2's inner xy goal to
`min(0.10 m, 0.4 × mission xy gate)`, disables goal-checker statefulness and
matches its progress radius to that inner tolerance. Four original parameters
are preserved/restored; the 10-second progress allowance and mission/home gates
remain unchanged. This policy is being built and has **not been validated by
the earlier `b349...` run**. Its source reasoning and pending live checks are
in [navigation-startup-validation.md](navigation-startup-validation.md).
The complete mission/scenarios/faults, final PDF/ZIP and full acceptance remain
unverified; no roadmap acceptance was added here.

The inner-goal correction built successfully with the prescribed command at
source `8383200e945f8b91af69c5afe04b0f788a6ae6bbad789c0cc851a20afced5e89`. Fresh package checks were 130 search tests with zero
errors/failures/skips and three detector tests with zero errors/failures plus
one existing skip. A fresh actual two-stop smoke has started; its scan/home
result and the required full route remain unverified. Build evidence is in
[data/navigation-inner-goal-build-20261201.json](data/navigation-inner-goal-build-20261201.json).

The `8383200...` live smoke later failed **11/16 views** during stopped
localization recovery with an epoch-discontinuity rejection. The planned
heading-critic diagnostic was refused because its selected action had already
finished, so it changed no parameter. The initial moving history probe failed
one startup historical-TF match; the separately predeclared 2-second-warmup
repeat had no history rejections but no qualifying motion and therefore also
failed B3. Four original navigation values were independently read back as
restored. Full execution/home/scoring remain unverified. See
[data/smoke-localization-epoch-failure-20261201.json](data/smoke-localization-epoch-failure-20261201.json).
The old world was then stopped and relaunched through the ordinary course
launch and configured initial pose, without a truth-seeded pose helper.

The coordinate-dependent map-to-odom translation guard was corrected to
evaluate the pose correction at a common fresh odometry-frame robot point.
The 0.5 m / 0.35 rad limits remain. New credited-image metadata retains full
source-time camera/base poses for the 3D audit. Source `02d1e0fd847575a52a67c44b70fc65f7e8df1d12f1ada836c674cd1b37e546a6` built with
134 passing search checks and three passing detector checks (one existing
skip); a fresh normally initialized Gazebo smoke has started. Its result and
full acceptance remain pending. See [epoch-reference-build-20261201.json](data/epoch-reference-build-20261201.json).

### Resumed exact-time build: all views reached, home still failed

The prescribed build of source `02d1e0fd847575a52a67c44b70fc65f7e8df1d12f1ada836c674cd1b37e546a6`
passed, with 134 search checks and zero failures/errors/skips; detector had
three checks, zero failures/errors and one existing skip. The subsequent
[recovery12 result](data/smoke-all-views-home-failure-20261201.json) reached
**16/16 views**, but failed `localization_recovery_attempts_exhausted` during
home return after **315.256029 wall /243.978 simulated seconds**. The home
recovery was triggered by scan P90 **0.504853 m**, then a later strict sample
had P90 **0.720 m**. These are scan-residual failures; the recorded covariance
values do not establish covariance as the cause. Both bounded recoveries
reported a strict healthy resume before the later failure. Return was
unverified, not successful.

All credited source images retained full source-time base/optical transforms.
The independent 90-wall-second collector passed A4/B3: **128** distinct images,
44 motion and 84 stationary, with **128/128** RGB-header/depth/image-time TF
matches, zero rejections, actual **2.000063 simulated Hz**, and median/P95/max
arrival ages **0.300/0.351/0.402 simulated seconds**. All arrays were empty;
this does not verify positive detections, markers or person accuracy.

The later explicit three-parameter AMCL trials, including the fresh
**9/16-view failed** run and its independently measured map-position error,
are retained in [odometry-validation.md](odometry-validation.md). Those
settings are not selected as a successful production profile.

The [tight-goal navigation record](navigation-goal-validation.md) documents the
subsequent focused MPPI policy change, its measured motivation and the fresh
trial protocol. Its live outcome remains unverified until actual results are
recorded.
