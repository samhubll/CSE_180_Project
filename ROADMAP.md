# Warehouse search roadmap

Goal: explore the warehouse with Nav2, recognize an unknown number of people,
report confirmed positions in `map`, and return to the starting pose.
The assignment in `README.md` is the specification. Submission is due
December 11 at 11:59 pm, with a demonstration during the assigned lab.

The current text progress map and remaining sequence are in
[finish-progress.md](docs/finish-progress.md). Historical session entries below
retain their original scope; final acceptance must match the current source.

## Active assignment closeout — revised December 4

The user explicitly replaced `CODEX_FINISH.md` with the original assignment in
`README.md` as the completion scope. The current text map is
[finish-progress.md](docs/finish-progress.md). Historical extended acceptance
records remain unchanged; they are not an additional 34-gate delivery condition.
The user now explicitly requests the report and ZIP **now**, stopping the long
run and further trials. This closeout delivers the current implementation and
honest measured results; it does not complete the unverified assignment checks.

- [x] Implement/build the C++ search and Python detector, with simulated time.
- [x] Inspect sensors/TF/Nav2 and measure detector range/settings.
- [x] Choose hardcoded warehouse waypoints and save the annotated map.
- [x] Verify median-depth projection, source-image TF, merging and RViz markers.
- [x] Build the height filter, pass 23/23 perception cases and verify the bounded
  ordinary added-person case (0.19888 m horizontal error, 112 source images).
- [ ] Finish the actual default full search, find both people within about
  0.5 m, record false positives/counts and return to the starting pose.
  **Unverified; further long-run validation is not planned for this closeout.**
- [ ] Run partial shelf-occlusion and weak-coverage added-person trials.
  **Untested; no further trials are planned for this closeout.**
- [x] Produce and visually inspect the report PDF, at most two pages, with
  inspection answers, map, detector settings/range, actual partial results,
  explicit unverified/untested items and one observed failure/cause.
- [x] Package the whole workspace, verify ZIP contents/integrity/extraction and provide
  the final demonstration commands and explanation checklist.
  A separate extracted-workspace rebuild is not run in this fast closeout.

Run 03 was cancelled at 144/592 views after a false high-height track; its
focused filter fix built and passed the ordinary-person check. Run 04 closed
as `cancelled/cancel_service` at **32/592 views**, after **935.902985535 wall
seconds**. It confirmed one standing person from 10 images with **0.240909 m**
horizontal error; the walking person was unvisited and has no current estimate.
The robot stopped, all three cleanup flags were true, and the outside owner
exited 1 with zero survivors. Full-route search and home return remain
unverified. The actual [two-page report](docs/report.pdf) was rendered and both
pages visually inspected. The whole six-package workspace ZIP passed integrity,
required-path and separate-extraction checks; its extracted source identity
matches. The extracted rebuild was intentionally not run, so the strict
packaging tool's overall result remains false. See
[the actual package receipt](docs/data/assignment-closeout-package-20261204.json).
The older milestone/session entries below preserve their original scope and do
not claim unobserved full-search success.

## Verified starting point

- [x] Repository is inside `/MRTP/CSE180/src`; the original assignment README is preserved.
- [x] `search` and `detector` build in ROS 2 Jazzy using `scripts/project.sh build`.
- [x] The warehouse, RViz, map, Nav2 actions and RGB-D streams are available.
- [x] The CPU YOLOv8n detector loads its model and publishes real inference results.
- [x] Detection headers matched source RGB timestamps and frame names in the setup check.
- [x] The C++ starter received depth, calibration, detections and a map transform.
- [x] VS Code has ROS terminal/tasks, C++/Python support, and the Codex extension.

The camera contract has been rechecked live: registered 320 x 240 RGB `rgb8`
and meter-valued depth `32FC1`, frame `oakd_rgb_camera_optical_frame`, active
camera rate 10 Hz in simulated time. The initial confidence threshold remains
0.5 and processing cap 2 Hz. Milestone 3 selected one CPU thread and explicit
640 inference size: actual trials reached 2 Hz in simulated time. Conditional
range/angle results are recorded; final whole-world search accuracy remains
unmeasured.

`search` retains the verified stationary perception slice: bounded timestamp
matching, robust depth projection, image-time TF, distinct-image track
confirmation and stable map markers. It now also contains an explicit C++
mission controller, supervised MRTP action workers, readiness/localization
checks, image-time scan-credit gates and recorded-home return logic. Default
`search` remains perception-only; full and smoke modes are explicit. This
new implementation still needs complete runtime acceptance. Unknown-person
coverage, full-route home return and final mission/report/archive results are
not yet verified. Short scan/home results have separate recorded scope. See
[sensor inspection](docs/sensor-contract.md), [implementation policy](docs/perception.md)
and [actual validation](docs/perception-validation.md). The
[December 1 implementation record](docs/implementation-progress.md) preserves
the failed integration attempts and separates fixes from unverified outcomes.

## Milestones

Dates below are working targets. Mark a milestone complete only after its
acceptance checks have actually passed, and record the evidence.

### 1 Verify the sensor contract

Target: November 16 to 18. Dependency: the working setup above.

- [x] Record live topic names, message types, resolutions, encodings and frames.
- [x] Record `CameraInfo` intrinsics: fx=K[0], fy=K[4], cx=K[2], cy=K[5].
- [x] Verify RGB/depth pixel registration and the calibration applicable to each stream.
- [x] Measure timestamp offsets, image rates and detector latency to size a bounded depth buffer.
- [x] Verify depth units, range limits and invalid/out-of-range pixel values.
- [x] Record robot-to-optical TF and explain optical x right, y down, z forward.
- [x] Record Nav2 action servers, useful MRTP Navigator methods, and both default people's truth positions.

Acceptance: record concise inspection notes with actual values and commands.
Keep truth positions in validation notes, separate from mission decisions.
Do not assume that matching image dimensions prove RGB/depth registration.

### 2 Implement the first working perception slice

Target: November 18 to 23. Dependency: milestone 1.

Implement the following in C++, extending `search`:

- [x] Buffer depth frames and match each detection's source timestamp to depth
  within a documented, measured tolerance. Reject stale or unmatched inputs.
- [x] Clip a central bounding-box region to image bounds, filter invalid depth,
  require enough valid support, and use its median. Document the ROI policy.
- [x] Project pixels into the optical frame using
  `X=(u-cx)*d/fx`, `Y=(v-cy)*d/fy`, `Z=d`, with correct units and calibration.
- [x] Transform a `PointStamped` into `map` using TF2 at the source image time.
  Reject unavailable timestamped transforms; retry or discard rather than
  substituting a latest transform.
- [x] Associate observations within M=0.6 m, maintain a running position estimate,
  count distinct source-image observations, and keep stable track IDs.
- [x] Require at least two observations before reporting a confirmed person.
- [x] Publish confirmed-person `MarkerArray` markers with stable IDs in `map`.

Acceptance: meaningful C++ checks cover projection, nonidentity transforms,
invalid depth, clipped boxes, unmatched timestamps, duplicate observations,
track confirmation and merge boundaries. Live observations produce finite,
confirmed map markers for a visible person while stationary; controlled
turning checks expose image-time versus latest-TF mistakes. Record actual
results before claiming accuracy. This is the first coding priority.

### 3 Measure the detector and plan coverage

Target: November 23 to 27. Dependency: milestones 1 and 2.

- [x] Use teleop to approach a person and record the distance at which detections
  become reliable, including view angle, threshold, resolution and processing rate.
- [x] Choose and justify confidence/rate settings using measured precision,
  false positives and latency on this computer.
- [x] Inspect the map, shelves and reachable floor in RViz. Choose hardcoded
  C++ waypoints and viewing headings using the approximately 70-degree field
  of view, measured range, shelf occlusions and spin coverage.
- [x] Save a map picture showing waypoint order, viewing directions and gaps.
- [ ] Close or explicitly justify the remaining reachable-floor coverage gaps
  and verify full open-area coverage. The revised exact-pose model sees all
  reachable safe-floor cell centers, but edge-floor gaps and continuous
  execution/recognition acceptance remain; full coverage is not established.

Acceptance: range and threshold notes contain measurements; the route covers
each reachable open area from useful viewpoints. Use warehouse geometry and
sensor reach to choose the route, not knowledge of where default people stand.

Measurement and planning deliverables are recorded in
[detector-range.md](docs/detector-range.md) and
[coverage-plan.md](docs/coverage-plan.md). Full coverage acceptance remains
**unproven**: the current 74-stop plan uses independently measured 2.7–8 m
radial range and a separate 2.611 m optical-depth minimum. It has approximately
99.7542% native-grid known-free visibility, leaving 3.1464 m² edge-floor gaps. Each
coarse safe target has a fixed viewpoint/heading passing 27 pose/yaw probes;
continuous execution and recognition remain unverified. The 52-stop evidence
remains labeled as historical. Map localization drift caused observed
accuracy failures. Neither geometric visibility nor read-only planner success
proves a completed search. The [near-range extension](docs/near-range-validation.md)
retains all 13 new trials, with nine post-cleanup repeats supplying 90/90
recognized and accurate localizations; its slight cropping and on-axis scope
remain explicit.

### 4 Integrate the Nav2 mission

Target: November 27 to December 2. Dependency: milestones 2 and 3.

The C++ state machine and supporting checks are implemented. The boxes below
remain **unchecked pending actual final runtime acceptance**; source presence
or an earlier stationary/unit test does not complete this milestone.

- [ ] Implement explicit mission states for waiting/localization, visiting a
  waypoint, scanning/spinning, returning home and completing the report.
- [ ] Initialize localization appropriately, wait for Nav2, and record the
  starting pose in `map`, including orientation.
- [ ] Use MRTP Navigator `GoToPose`, `Spin`, `IsTaskComplete` and `GetResult`.
  Handle rejected goals, failures, timeouts and cancellation visibly.
- [ ] Keep perception callbacks running during navigation. MRTP Navigator spins
  its node internally: choose executor ownership deliberately and avoid adding
  it to an executor that conflicts with its internal spin calls.
- [ ] Run search, Navigator and detector on simulated time.
- [ ] Finish all waypoints, return to the recorded pose, then print only
  confirmed people with map coordinates and observation counts.

Acceptance: a complete default-world mission reaches its phases in order,
perception remains live during movement, navigation failures are handled,
and the robot returns to its actual recorded home within 0.25 m xy and
0.10 rad yaw, with successful actions, stopped motion and verified cleanup.
The full compiled route has 74 stops and 592 required views. Record achieved
view evidence, actual home error and task results. Use Nav2 for motion and
obstacle avoidance; a smoke subset or planned path does not satisfy acceptance.

### 5 Validate accuracy and unknown placements

Target: December 2 to 7. Dependency: milestone 4.

- [ ] Run the default world and find both people, with each position error
  within about 0.5 m of Gazebo truth. Record estimates, truth and errors.
- [ ] Add people in new places, including partial shelf occlusion and an area
  with weak coverage; measure misses and false positives.
- [x] Test repeated views, two people closer than 0.6 m, stale/missing input,
  unavailable TF and an unreachable waypoint. Current-source bounded fault
  and close-pair evidence is recorded separately from full-search acceptance.
- [x] Check that repeated boxes from one image do not inflate observation counts.
  The closed close-pair diagnostic corroborated 39 source-qualified two-box
  cases with one admission and a same-source rejection into the same track.
- [x] Observe at least one failure and explain its supported cause/limits.
  The range20 short mission failed0/16 at bounded localization recovery;
  later actual particles omitted a better sensor-fitting pose region.
  [Closed evidence](docs/amcl-range20-particle-support-20261202.md) separates
  the observed support limitation from unproven causes of its earlier loss.
  The [close-pair diagnostic](docs/depth10-close-pair-validation-20261203.md)
  now records the actual merge limitation; it is not person-search success.
- [ ] Fix concrete failures and repeat the relevant end-to-end cases.

Acceptance: keep reproducible scenario descriptions and measured results.
The number and positions of people must come from observations, not fixed
expectations that only work in the default world.

### 6 Prepare the submission and demonstration

Target: December 7 to 10; submit by December 11 at 11:59 pm.

- [ ] Produce the report, at most two pages: inspection answers, waypoint
  rationale/map, detector/threshold/measured range, default-world error table,
  and one observed failure with its cause.
- [ ] Build and run from the documented setup and check dependency/model paths.
- [ ] Package the entire CSE180 workspace as a ZIP and verify the archive opens.
- [ ] Practice explaining optical axes, image timestamps and TF2, robust depth,
  the 0.6 m merge rule, and the limitations when two people stand close together.
- [ ] Prepare a repeatable lab demonstration and record which validations passed.

## Working record

For each milestone, add the commands, test conditions and observed outcomes
to tracked inspection/validation notes. Keep raw large logs, model weights
and generated build files out of Git. Report untested behavior as untested.
The initial setup commit is a baseline for later focused changes.

### November 15 session: milestones 1 and 2

Completed the sensor-contract and first-perception acceptance checks in the
running Gazebo warehouse. [Inspection notes](docs/sensor-contract.md) record
active-camera registration/calibration, meter depth and observed `+inf`,
10 Hz simulated-time images, 2.442–3.279 s initial detector lag, optical TF,
Nav2 API/actions and validation-only truth. The measured timing supports the
20 ms depth tolerance, 5 s image-age limit and 8 s/160-frame buffer.

`bash scripts/project.sh build` passed; the selected `search` and `detector`
package checks passed, including 18 C++ tests and source lint/static analysis.
The detector's existing copyright check remains skipped. The workspace-wide
test-result total also includes older course-package results; see the scoped
[validation record](docs/perception-validation.md) for commands and evidence.

After manual Nav2 positioning in Gazebo, the final node confirmed a real
stationary person on its second distinct image. The 40-second stationary
capture and 70-second turning capture each retained one stable marker ID,
with no nonfinite markers or per-box header mismatches. In-window detections
matched depth exactly; startup sources outside new depth/TF history were
rejected rather than localized with latest data. Both controlled spin actions
succeeded. One delayed turning image exhibited 0.772190 rad of image/latest-TF
heading disagreement; the source-time localizer kept the existing track.
Actual RViz inspection showed the map and green person marker with Global
Status Ok. Raw logs/screenshots are ignored under `setup-logs/`.

This completes the first slice, not the final assignment. Whole-world counts,
unknown placements, reliable detector range, coverage, autonomous navigation,
return-home behavior and the final report remain unverified. Next: milestone 3.

### November 15 session: milestone 3 measurements and coverage plan

Recorded [25 trials / 250 distinct processed images](docs/detector-range.md)
with a criterion fixed before testing: at least 8/10 recognized images and
8/10 correctly localized images (within 0.5 m), plus confirmation from two
source images. The original Gazebo/ROS setup was reused; simulated time was
used throughout. Manual Nav2 positioning and short keyboard-teleop approaches
were confined to Gazebo. Both original people were restored after validation.

The frontal 19.961 m case passed 10/10, but side profiles missed at 11.335 and
13.940 m. At 8.741 m, recognition/depth support passed while unseeded map
accuracy failed (0.590 m; 0.675 m after no-motion updates). Those failures
remain in the results. After an explicitly acknowledged, validation-only
robot-pose initialization, three nearby side trials at 8.599–8.741 m passed
10/10 each. Production search still uses image-time TF and no Gazebo truth.
Near-2.058 m front/side/rear images cropped the head/upper body and all missed;
a partly shelf-hidden person at 5.741 m also missed. These observations do
not establish a universal recognition range or a depth-support maximum.

Selected CPU threads 1, requested inference size 640 (observed FP32 tensor
1×3×480×640), confidence 0.5 in both detector/search and simulated-time cap
2 Hz. The 250 trial images arrived at 2 source Hz; independent latency median
was 0.300 simulated seconds. Seven-thread inference was much slower on this
loaded computer. No false person boxes were observed in the inspected static
views, including three ten-image empty controls; this is not an unknown-scene
false-positive-rate guarantee. The measured poses, rates, scores, ROI support,
actual search acceptance/rejections and accuracy are in the tracked
[CSV](docs/data/detector-trials.csv).

The geometry-only [C++ plan](search/include/search/coverage_plan.hpp) has 52
stops and eight 45-degree viewing headings per stop, using a conservative
3.2–8 m annulus, a ±10-degree heading gate, 0.5 s settling and at least 2 s
stationary dwell with two fresh processed-image stamps. The
[annotated map](docs/assets/coverage-plan.png) identifies order, directions,
unknown areas and gaps. Fine-grid visibility is 99.325% of known-free floor
and 99.885% of reachable safe floor. About 8.640 m² remains uncovered by
that model, including 1.1925 m² of reachable safe floor. Three rack-tip
refinements substantially reduced the northern pocket gap; they require
0.05 m actual map-position accuracy before future scan credit. Full coverage
acceptance is still unproven; the new unchecked gap item records this.

Read-only Nav2 checks returned valid paths for all 52 final legs (285.941 m
total, excluding return home), each with zero planned endpoint xy error;
no robot motion was commanded by the checker.
`bash scripts/project.sh build` passes. Fresh selected-package checks pass:
25 C++ behavioral tests plus cppcheck/CMake/style/XML checks (search: 51
reported tests, no failures/skips); detector: 2 checks passed and its existing
copyright check skipped. A cppcheck macro-namespace parse issue was fixed in
the test fixture without suppressions or changes to geometry/test behavior.
Raw results are under ignored `setup-logs/milestone3/`.

Temporary project/teleop nodes are stopped; the original warehouse/Nav2/RViz
launch remains running with the robot stationary at the last test area.
Next is milestone 4 integration, including localization readiness/drift
handling, measured scan completion and return-home states. Route gap review
and final unknown-placement/mission accuracy remain required; no autonomous
search mission or return-home behavior was executed or implemented here.

### December 1 session: implementation present, final validation pending

Implemented explicit C++ mission states, supervised MRTP Navigator action
processes with wall deadlines/two-attempt budgets, cancellation/cleanup,
legitimate map/AMCL/laser readiness and localization-epoch handling. Perception
keeps its timestamp-matched robust depth/image-time TF behavior. Scans have
separate processed-image evidence, so empty arrays count while duplicate,
transit and old-heading frames do not. Actual starting map xy/yaw is recorded
before movement; achieved return and stopped cleanup gate successful completion.
These are implementation facts, not a full-mission PASS.

The revised geometry-only route has 72 stops with eight stationary headings
per stop. New near-range trials measured 90/90 recognized and accurately
localized images in the nine post-cleanup repeats. All 130 trial images,
the four supplementary duplicate-search setup warnings, source-time rejection
evidence and restored default-world proof remain documented. The route uses
2.7–8 m radial range plus a 2.611 m usable optical-depth minimum; it does not
remove the retained 2.058 m failures or claim near-sector edge performance
from on-axis measurements. Current full-floor and execution-sensitivity gaps
remain explicit in the coverage notes.

Three earlier one-stop integration attempts failed before completing any of
their eight views: AMCL covariance roundoff rejected valid near-zero values;
a subsequent run had no simulation clock after the included display/world
shutdown; a third was falsely blocked by a known-hit-fraction gate despite
61 known laser hits and 0.060/0.090 m median/p90 residuals. The retained
[implementation record](docs/implementation-progress.md) gives exact result
paths and durations. Focused fixes now tolerate covariance down to -1e-9,
run RViz separately from the warehouse, and require at least 40 known finite
hits with unchanged 0.20/0.50 m residual limits while retaining unknown-hit
diagnostics. Their affected live checks still need repetition on final code.

Build/run helpers now distinguish stationary perception, smoke and full
missions, embed a source/configuration identity and preserve new result paths.
Read-only C++ environment collection, independent one-to-one scoring,
explicit C++ uncertainty injection, a strict 34-gate acceptance matrix and
whole-workspace extraction/build packaging tools are available. The final
Release build/scoped checks and live acceptance remain in progress. No full
mission, final report PDF, extracted ZIP build, unknown-placement success or
oral demonstration is certified by this record. All milestone 4–6 acceptance
boxes remain unchecked until actual final evidence supports them.

### December2 one-hour checkpoint

The[current closeout](docs/hour-closeout.md) retains the failed0/16 AMCL trial,
passing184search checks, actual side-on miss/frontal10-image perception result,
observed green-marker/Gazebo demonstration and an unfinished six-package ZIP
whose independent extracted build passed. Strict final audit remains incomplete:
8/34PASS,26requirednotpassed. Full missions are0/2. No milestone4–6 completion
box is checked; localization, full scenarios, remaining coverage/fault checks,
actual report PDF and final submission packaging still require observed success.

### December 3: depth-limit regression and current progress map

The first 74-stop default full attempt was cancelled after47/592views when
cropped-person boxes produced two background-depth confirmed extras. Its failed
score and cleanup evidence are retained. A focused10m operational depth cap
keeps the timestamp-matched central-ROI median, support rules and image-time TF;
it does not claim reliable10m recognition or expand the8m coverage model.
Current source9df passed the prescribed build and218Search checks; detector
reported3checks with one existing skip.

- [x] Observe current-source RViz map/localization/confirmed marker and Gazebo
  robot motion. [Actual GUI evidence](docs/depth10-gui-observation-20261203.md)
  supports G4 only, independently of full-mission success.
- [x] Complete independent audit of both current-source16-view/home qualifiers.
  Both completed16/16, stopped and restored seven controller values. Standing
  errors were0.149326/0.236689m with0extras; all224admissions matched realNN,
  depth10 and image-timeTF. [Actual record](docs/depth10-live-validation-20261203.md)
  retains the full-scorer misses and rawloss5+4. Neither is a full mission.
- [ ] Repeat affected faults, both complete scored full scenarios, remaining
  coverage checks, final PDF and whole-workspace packaging, then the final
  conjunctive34-gate test.

Parent a956's9/34matrix is historical after the depth-limit behavior change.
The current interim matrix is15/34PASS and19not passed, including actual same-source build/scoped receipts, live contract, bounded motion/marker checks and current observed GUI. [Receipt derivation](docs/depth10-build-receipts-20261203.md) distinguishes the original test execution from new read-only checks. No milestone4–6 completion or final fresh acceptance is claimed. The
[current text roadmap](docs/finish-progress.md) marks the active step.

Current9df closed fault evidence supports F1/F2/F5/F7: [firstfour and original failed wrapper](docs/depth10-basic-faults-validation-20261203.md), [successful F1/F2 retry](docs/depth10-f1-f2-retry-validation-20261203.md). The covariance result does not complete positive-epoch F6. Original batch1/partial flags and source-timing correction remain; positive faults, full missions, coverage, final report/archive and fresh full acceptance remain unverified.

### Current positive-fault validation, December3

F4historicalTF, F6guardedpositiveepoch and F3retry03's bounded case/source/stop checks passed current9df independent closed review with ordinary8-view/home recovery. The actual interim evaluator is18/34PASS,16not passed, exit1/INCOMPLETE. F3retry02's failed2/8recovery is retained; retry03's canonicalowner0 and roottool143/missingouterreceipt are both explicit, with noouter0 or transport-fix claim. See [text progress](docs/finish-progress.md) for measured source, raw, Native and cleanup scope.

The positive fixture was removed and all25nonrobotincludes/default people/physics verified. The locked close pair is placed and body-verified; its private C++long-view diagnostic is running, with NN/depth/merging still unverified. Obstacle/coverage checks, full default/combined missions, final report/ZIP/extracted build and final fresh suite remain pending.

### Close-pair diagnostic, December 3

The private D4 diagnostic completed eight long views and home; 39 actual two-box sources corroborate valid depth/image-time TF points within 0.6 m and one stable track. All-four scoring retains one match/three misses/exit1; this is the required limitation diagnostic, not full-search success. [Measured record](docs/depth10-close-pair-validation-20261203.md). The evaluator is 19/34 PASS, 15 not passed, exit1. Pair fixtures are removed; obstacle main/watcher are active and its removal/recovery acceptance remains pending.

### December 3: temporary obstacle and scenario cleanup

Current source `9df914ef…` passed E5's bounded-failure/removal/recovery branch
and the scoped F8 cleanup check. The obstacle run failed explicitly at 2/16
views; after owned removal, the separate normal run completed 16/16 and returned
within 0.028916 m/0.038899 rad. Independent source/TF/Native, seven-value readback,
stopped motion, observed action terminals and publisher ownership are recorded
in [the validation note](docs/depth10-temporary-obstacle-validation-20261203.md).
All partial flags, misses and nonzero shutdown codes remain explicit.

The interim saved-receipt evaluator returned exit 1 with 21/34 PASS and 13 not
passed. This is not the final fresh suite. Full default attempt v15 was cancelled
before movement at 0/592 because its startup helper read the wrapper log rather
than Search's mission log. The new supervisor corrects the log path while retaining
source, timeouts and criteria; a complete route remains unverified. See the
[current text progress map](docs/finish-progress.md).
