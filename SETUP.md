# Project setup

The reference specification is the original assignment in [README.md](README.md).
On December 4 the user requested the report and workspace ZIP immediately,
with the long route stopped and full-route validation explicitly unverified.
The closed run completed 32/592 views and confirmed the standing person within
0.241 m; the walking person and recorded-home return remain unverified.
See [the current progress map](docs/finish-progress.md) and
[actual evidence](docs/assignment-validation.md). Historical `CODEX_FINISH.md`
fault/proof campaigns are optional records.

The C++ `search` node now contains perception and an explicit autonomous mission
controller. Its default mode remains **stationary perception**. The prescribed
build, 23 C++ perception checks and bounded ordinary-person trial passed.
Partly hidden and weak-coverage added-person cases remain untested in this
closeout. Implemented code and these bounded checks are not full-mission evidence.
See [ROADMAP.md](ROADMAP.md) and the [implementation record](docs/implementation-progress.md).

The delivered files are [the two-page PDF](docs/report.pdf) and
`/MRTP/submissions/CSE180-assignment-closeout-20261204.zip` (11,081,505 bytes).
The [package receipt](docs/data/assignment-closeout-package-20261204.json)
records verified ZIP integrity, all six source packages, the report and separate
extraction; the extracted rebuild was not run. To copy the archive to a Windows
host, run Docker's copy command from the host:

```powershell
docker cp mrtp-jazzy:/MRTP/submissions/CSE180-assignment-closeout-20261204.zip .
```

## Environment and build

Open this repository in the `mrtp-jazzy` course Docker container:

```text
/MRTP/CSE180/                         actual project workspace
  src/CSE_180_Project/                this Git repository
    search/                          C++ perception, mission and validation tools
    detector/                        Python YOLO person detector
    scripts/                         build/run/acceptance/packaging commands
    docs/                            measured records, map and report source
/MRTP/MRTP/install/setup.bash         required external course overlay
/opt/cse180-project-venv              detector/colcon Python environment
/opt/cse180-models/yolov8n.pt          external pretrained model
```

Read the preserved [assignment README](README.md). From the repository:

```bash
cd /MRTP/CSE180/src/CSE_180_Project
bash scripts/project.sh build
source scripts/ros-env.bash
```

The build enters `/MRTP/CSE180`, sources ROS Jazzy and the MRTP overlay, and
uses `python3 -m colcon` from the ML environment. It builds `search` and
`detector` in **Release** mode. Pressing **Ctrl+Shift+B** in the attached VS
Code window runs the same task. Do not run native ROS commands in Windows
PowerShell. On a Windows host, use the configured Docker tasks or, for example:

```powershell
docker exec -it mrtp-jazzy bash -lc 'cd /MRTP/CSE180/src/CSE_180_Project && bash scripts/project.sh build'
```

The newer mission/RViz task entries expect a Linux/container window. The same
`docker exec` pattern runs their Bash commands from a Windows host.

The default overlay is a sibling MRTP workspace. For an extracted workspace
elsewhere, explicitly locate the actual external overlay:

```bash
export CSE180_MRTP_SETUP=/MRTP/MRTP/install/setup.bash
bash /path/to/extracted/CSE180/src/CSE_180_Project/scripts/project.sh build
```

Do not treat the original workspace's existing `install/` as portability proof.
The packaging tool separately extracts and rebuilds all archived packages.

## Start the simulation and display

Use separate Bash terminals/tasks, checking for an existing launch first:

```bash
bash scripts/project.sh warehouse
# Separate terminal, if a project RViz instance is not already running:
bash scripts/project.sh rviz
```

The warehouse helper refuses a duplicate course launch. A new launch uses
`use_rviz:=False use_sim_time:=true`; RViz runs as a separate process with
`search/config/people.rviz`. This separation matters: the course's included
RViz process can shut down the entire world when RViz exits. A config hot-load
crashed RViz during integration and exposed that shutdown coupling. Close and
restart the separate project display when changing its configuration.

The helper includes the course launch through `search/launch/warehouse.launch.xml`.
It applies a bounded 15-second simulated-environment bond grace to the two
lifecycle managers, with simulated time enabled. Search retains its independent
three-second wall watchdog. See [the launch record](docs/lifecycle-launch-validation.md)
for the retained clock-pause failure and its historical validation plan; that
fault campaign is optional under the original assignment scope.

The project RViz configuration shows `/map`, TF/localization and reliable,
transient-local `/people/markers` in fixed frame `map`. Confirmed people are
green spheres after at least two distinct source images. A finite marker
number alone does not prove that RViz rendered it; inspect the actual GUI.
An empty display can also mean no visible person has yet been confirmed.

View the desktop at [noVNC](http://localhost:8080/vnc.html?autoconnect=true&resize=scale).
The current session uses persistent Xvfb display `:2`, with root-owned tmux
sessions `cse180-display`, `cse180-window-manager`, `cse180-vnc`,
`cse180-novnc`, `cse180-warehouse`, `cse180-rviz` and `cse180-detector`.
The noVNC endpoint returned HTTP 200 in the integration check; GUI observation
remains a separate acceptance item. The corresponding logs are under ignored
`setup-logs/final/`. Inspect existing processes/sessions before starting
replacements; avoid duplicate simulators, displays or detector nodes.

## Choose perception, smoke or full mission explicitly

For stationary perception, start one detector and one search process:

```bash
bash scripts/project.sh detector
# Separate terminal:
bash scripts/project.sh search
```

`search` selects `mission_mode:=perception` and sends no motion goals. The
YOLO defaults are one CPU thread, requested inference size 640, confidence
0.5 and a 2 Hz simulated-time cap. The search threshold is also 0.5. Only
`detector` is Python; robot-side mission, geometry and collectors are C++.
All simulation-facing project nodes, including Navigator, require/use
`use_sim_time:=true`.

Stop the standalone perception process before a mission. The mission wrapper
refuses an existing search process, takes a process lock, preserves prior
results and checks the detector's actual settings. It starts a detector only
if absent, and cleans up only the detector/processes that it owns.

```bash
# Full compiled route: 74 stops, eight headings each, 592 required views.
bash scripts/project.sh mission full /tmp/cse180-validation/default-run-01/result.json

# Separate, later integration subset; never run both commands concurrently.
bash scripts/project.sh smoke /tmp/cse180-validation/smoke-run-01/result.json \
  -p smoke_waypoints:=2 -p smoke_start_index:=0
```

Use a **new output path** on every run. The wrapper saves `.mission.log`,
optional owned-detector `.detector.log`, `.events.jsonl` and per-action result
files beside the mission result. It embeds a source/configuration identity
and rejects a mismatch with the compiled implementation. The default wrapper
path is a new timestamped directory under `setup-logs/mission/`.
Use absolute result paths: `project.sh` enters the workspace before launching
the wrapper. On this Windows/9p mount, Linux `/tmp` avoids synchronous evidence
writes on the host filesystem. Copy each completed run's directory into the
repository's ignored `setup-logs/` afterwards; preserve failed runs too.

The full route is hardcoded C++ map geometry; it never reads person truth or
stops at a known count. Its current model requires radial range **2.7–8 m**,
a separate usable optical-axis depth of at least **2.611 m**, and FOV 1.25 rad.
The [annotated map and coverage record](docs/coverage-plan.md) retain all edge
floor and remaining gaps. Nominal native-grid visibility is approximately
99.7542% of all known-free floor, with **3.1464 m²** of edge-floor gaps; all
nominal safe-floor cell centers are visible. The 74-stop plan also passes the documented 27-point
pose/yaw probes with a fixed viewpoint/heading witness per coarse safe target.
Finite probes do not certify every possible pose, full-body visibility or
recognition; neither those percentages nor finding default people prove a
complete warehouse search.

Allow a sustained full run. Settling/dwell alone is
`74 × 8 × (0.5 + 2.0) = 1480` simulated seconds, before travel, turning,
retries, delayed-image drain and return. A two-stop smoke run cannot stand in
for this route. Actual mission time must be recorded.

## Mission behavior and safety gates

The controller has explicit startup, recording-home, traveling, arrival,
turning, settling, collecting, recovery, return, finalization and terminal
states. Before movement it checks a progressing clock, map, actual AMCL pose,
live camera/detector streams, odometry, TF, Nav2 servers and a laser/map
consistency diagnostic. The course FAQ calls the pose source `/amcl`; the
live installation exposes **`/amcl_pose`**, of type
`geometry_msgs/msg/PoseWithCovarianceStamped`, with reliable/transient-local
QoS. `/amcl` is a node name here, not the pose topic. `amcl_topic` is configurable.

Readiness accepts covariance roundoff down to -1e-9 but rejects substantive
negative/high/nonfinite covariance. At least 40 known finite laser hits must
have median map residual at most 0.20 m and p90 at most 0.50 m. Unknown hits
are recorded, not used as residuals; no minimum known-hit fraction is imposed.
The scan-health domain is finite returns up to `scan_quality_range_m=8.0` m
within the actual sensor bounds. Full-range residuals remain separate logged
diagnostics and do not drive readiness. This explicitly changed domain needs
fresh live validation; its numeric residual/support thresholds are unchanged.
The current profile uses `likelihood_field_prob` after a bounded stationary
[scoring comparison](docs/amcl-likelihood-scoring-diagnostic-20261202.md).
The retained qualification record also tests the course alpha4=0.2 proposal spread after
the retained [repeat-qualification failure](docs/amcl-lfp-repeated-short-validation-20261202.md).
Those candidate qualification campaigns are historical; current full-route
behavior must be reported from the actual default run. Small covariance and
scan agreement are useful diagnostics, not truth accuracy proof.
Pose jumps/clock rewinds explicitly invalidate incompatible epochs,
quarantine perception state and prevent successful completion. Production
never queries Gazebo truth or invokes the validation-only pose initializer.

The mission records its **actual localized starting map xy/yaw** before
movement, independently of the route's nominal seed. Each MRTP action runs
in a supervised owned C++ child process, keeping its internally spinning
Navigator separate from the perception executor. The controller applies wall
watchdogs and independent Nav2 cancellation/process cleanup, with at most two
attempts. It distinguishes rejected, aborted, cancelled and timed-out actions.
Computed paths do not count as executed arrivals.

Travel uses a position-only Nav2 goal, followed when needed by a separate
MRTP `Spin` to the required heading. The position action uses the existing
inner xy margin and a 3.2 rad yaw allowance. Actual view/home acceptance still
requires the declared xy/yaw gates, stopped motion and fresh source-time
evidence. Normal heading alignment has its own bounded action; failures and
pose corrections retain the shared retry budget. The actual default full run
must provide execution evidence; the coupled-goal failure is retained history.

A view requires the waypoint's actual xy gate (0.25 m ordinary, 0.05 m for
tight goals and 0.03 m at the bounded pocket viewpoint), yaw error at most
10°, linear speed at most 0.02 m/s and
angular speed at most 0.03 rad/s, 0.5 simulated seconds settling and at least
2.0 seconds dwell. At least two unique processed source images captured after
settling must satisfy the **image-time** pose/heading/odometry gates. Empty
arrays count as processed views and create no people. Transit, repeated and
old-heading frames cannot complete a view. Movement resets its evidence.

Perception preserves the bounded 8-second/160-frame depth history, 20 ms
matching tolerance, central-ROI median/support checks and source-time TF.
Usable pixel depth is limited to 0.3–10 m. After image-time TF and before
tracking, configurable `min_person_height_m=-0.25` and
`max_person_height_m=2.5` bounds reject implausible map heights. This assumes
floor-standing people on the flat map at z=0; elevated people may be rejected
and false points within the band remain possible.
There is no latest-TF localization fallback. Accepted map observations merge
within 0.6 m and confirm after two distinct source images; markers retain
stable IDs within a compatible session. At the last view, bounded delayed
processing precedes freezing results. Successful return needs actual xy error
at most **0.25 m**, yaw error at most **0.10 rad**, stopped motion and verified
cleanup. Failed views or failed return remain incomplete.

Exact thresholds, commands and evidence policy are in
[mission-validation.md](docs/mission-validation.md),
[perception.md](docs/perception.md) and
[failure-test-protocol.md](docs/failure-test-protocol.md).

## Stop and check cleanup

```bash
bash scripts/project.sh cancel
# Or Ctrl+C in the owned mission terminal, then wait for cleanup.
source scripts/ros-env.bash
ros2 topic echo /odom --once
```

Check a fresh odometry stamp and stopped speeds, the result's cleanup fields,
and no remaining owned Navigator goal/worker or teleop publisher. Do not run
teleop, full mission, smoke mission and stationary search simultaneously.
Keyboard teleop is simulation-only; press `k` before quitting it. Stop owned
standalone detector/RViz terminals with Ctrl+C when finished. Preserve the
warehouse if still needed for the next validation.

## Tests, measurement and independent scoring

Run fresh scoped checks; a workspace-wide old summary may include unrelated
course packages or stale results:

```bash
source scripts/ros-env.bash
cd "$CSE180_WS"
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 python3 -m colcon test \
  --packages-select search detector --return-code-on-test-failure \
  --event-handlers console_direct+
python3 -m colcon test-result --test-result-base build/search/test_results --verbose
python3 -m colcon test-result --test-result-base build/detector --verbose
cd "$CSE180_PROJECT_ROOT"
ruby scripts/acceptance-results.rb --identity
```

Tests cover perception geometry/bad input, view credit/timing/action outcomes,
localization quality, coverage and one-to-one scoring. Validation executables
are installed with the normal testing-enabled build. A passed unit suite does
not prove full route execution, GUI rendering or independent person accuracy.

For an independent live contract/motion capture, run the read-only C++ probe
while the actual mission owns motion:

```bash
identity=$(ruby scripts/acceptance-results.rb --identity)
ros2 run search environment_probe --ros-args -p use_sim_time:=true \
  -p duration_wall_sec:=60.0 -p require_motion:=true -p amcl_topic:=/amcl_pose \
  -p source_identity:="$identity" \
  -p output_path:="$CSE180_PROJECT_ROOT/setup-logs/final/motion-environment-01.json"
```

`require_motion=true` needs real moving source images. The probe measures
source/header/depth/TF matching, actual phases/rates/latency, settings and
finite markers without goals or Gazebo truth. Its hypothetical 3 m ray's
source/latest-TF displacement is not localization accuracy. Corroborate its
contract checks with actual search logs and observed RViz/Gazebo evidence.

The original [detector-range record](docs/detector-range.md) retains the
25 trials/250 images, including 2.058 m failures and AMCL-related accuracy
failures. The [near-range extension](docs/near-range-validation.md) records
13 trials/130 images; nine post-cleanup repeats support the conditional new
near bound. It discloses slight head cropping, on-axis scope and the four
supplementary duplicate-search trials. Do not merge timestamps across
restarted Gazebo epochs:

```bash
ruby scripts/summarize-near-trials.rb
```

For a new stationary range trial, supply validation truth only to the separate
collector, keeping detector and search confidence equal:

```bash
bash scripts/measure-trial.sh "$TRIAL_LABEL" "$TARGET_MODEL" \
  "$TARGET_X" "$TARGET_Y" "$TARGET_YAW" "$CONFIDENCE" 10
```

Production never reads the independent [scenario catalog](docs/scenarios.json).
The [protocol v2](docs/added-placement-protocol.md), which combines three added
placements and a second-home check in one full five-person run, is preserved
as an **optional historical campaign**. The original-assignment delivery uses
bounded ordinary, partly hidden and weak-coverage observations with honest
outcomes; it does not require that combined run or a second starting pose.

Score actual complete or failed results with the C++ one-to-one scorer:

```bash
ros2 run search score_mission "$MISSION_RESULT" docs/scenarios.json \
  default-world "$SCORING_RESULT"
```

It reports misses/extras and requires at least two source images and at most
0.5 m horizontal error per one-to-one match. A failed/short mission cannot
produce a full-search scoring PASS. The scorer's synthetic `--self-test`
checks mechanics only. The combined added-person search and close-pair
diagnostic are optional historical experiments, not assignment completion
requirements; their existing outcomes remain unchanged.

Optional historical fault experiments, including the C++ uncertainty fixture
and other bounded injections, are documented in
[failure-test-protocol.md](docs/failure-test-protocol.md). For example, during
an independently started active mission:

```bash
ros2 run search validation_fault --ros-args -p use_sim_time:=true \
  -p acknowledge_validation:=true -p mode:=uncertain_localization \
  -p duration_wall_sec:=2.0 -p source_identity:="$identity" \
  -p output_path:="$CSE180_PROJECT_ROOT/setup-logs/final/localization-fault-01.json"
```

A zero fixture exit means a fault was injected, not that mission handling
passed. The separate `validation_initial_pose` helper is never production
recovery; any truth-seeded controlled trial stays explicitly labeled.

## Assignment report and submission ZIP; optional extended acceptance

```bash
# Optional extended CODEX_FINISH suite; separate from assignment delivery:
bash scripts/acceptance.sh --full --output-dir setup-logs/final-acceptance
```

The optional historical full suite runs a fresh build/scoped checks and evaluates its 34 A–G
gates against hashed, source-identified scenario artifacts. Those gates are
not the original-assignment completion checklist. It writes
`acceptance.json` and `acceptance.md`. A gate required by that optional suite
with FAIL, BLOCKED, pending or stale evidence returns nonzero. `--automated`
can report automated success
with **OVERALL INCOMPLETE**; `--evaluate-only` explicitly skips build/test
reruns. Neither option replaces the observed default full mission. The student's
oral explanation remains a separate [manual demo checklist](docs/demo-checklist.md).

The intended final PDF is `docs/report.pdf`, with editable `docs/report.tex`.
After measured full-mission results have been inserted, build and inspect it:

```bash
# Replace these paths with the actual completed default run and its score.
bash scripts/render-report.sh "$FULL_RESULT" "$DEFAULT_SCORE" \
  "$ENVIRONMENT_RESULT" docs/assets/coverage-metrics.json docs/report.pdf
pdfinfo docs/report.pdf
```

The renderer creates the data macros from those actual inputs, compiles twice,
checks the page count/overfull boxes and prints the retained PNG render directory.
Inspect those pages; running LaTeX directly without the generated macros is not
the complete report command.

Verify at most two pages, every required section, actual full-world results,
and legible/unclipped rendered pages. Report source alone is not PDF/layout
acceptance. The December 4 [report PDF](docs/report.pdf) contains the actual
partial default result; both pages were rendered and visually inspected.
It explicitly labels the cancelled route and unverified home return.

For the archived December 4 **partial** result, regenerate the score at the
current extraction path before rebuilding its report:

```bash
source scripts/ros-env.bash
report_work=$(mktemp -d /tmp/cse180-partial-report.XXXXXX)
"$CSE180_WS/install/search/lib/search/score_mission" \
  "$CSE180_PROJECT_ROOT/docs/data/assignment-closeout-default-20261204.json" \
  "$CSE180_PROJECT_ROOT/docs/scenarios.json" default-world "$report_work/score.json"
# Expected scorer exit 1: the stored run was cancelled, not a complete search.
bash scripts/render-report.sh docs/data/assignment-closeout-default-20261204.json \
  "$report_work/score.json" docs/data/assignment-full04-performance-summary-20261203.json \
  docs/assets/coverage-metrics.json "$report_work/report.pdf"
```

```bash
bash scripts/package-workspace.sh
```

The archive is made from the **entire actual `/MRTP/CSE180` workspace**, not
only this repository. It inventories all six source packages (`gotogoal`,
`patrol`, `safedrive`, `scout`, `search`, `detector`), preserves required source
and configuration/report, verifies ZIP integrity/expected paths, extracts to
a new separate temporary directory and rebuilds all archived packages. The
original CSE180 install/build prefixes are cleared during that extraction
build. Existing machine-specific installed binaries are not build proof.

Default ZIP/hash/verification outputs are outside the workspace under
`/MRTP/submissions/`; the actual filename, bytes, SHA256 and extraction-build
status are recorded in its `.verification/packaging.json`. Explicit exclusions
are regenerable `build/`, `install/`, `log/`, Git metadata, caches, raw
`setup-logs/`, model blobs and credential files. Required source packages are
not silently omitted. `--no-extracted-build` leaves packaging incomplete and
returns nonzero. The external ROS Jazzy/course MRTP overlay and detector
setup are documented dependencies, not archived cached-install substitutes.
Keep generated ZIPs and large raw artifacts out of source commits.

The requested December 4 fast closeout uses `--no-extracted-build`: ZIP
integrity, required paths and separate extraction are checked, but a new build
of the extracted six-package workspace is not run. That flag deliberately
leaves the strict packaging tool's overall `pass=false` and a nonzero exit;
read its individual archive checks rather than claiming a rebuild PASS.

## Recreate detector dependencies

The course image must provide ROS Jazzy, Nav2/Gazebo and the built MRTP
`navigation`/`gazeboenvs` overlay. Detector weights and its ML environment are
external to Git; recreate them inside the course container with:

```bash
bash scripts/setup-detector.sh
```

`requirements-detector.txt` and that script pin the paired CPU Torch/torchvision
and detector packages. Model identity/actual settings are recorded in the
range notes. The acceptance/report/archive commands additionally need Ruby,
zip/unzip, pdfinfo/pdftoppm and LaTeX; retain those tools in the demonstration
container or install their documented OS equivalents. The original assignment
README stays unchanged. Commit and push completed logical units as authorized
in `AGENTS.md`; do not upload to the course submission system automatically.
