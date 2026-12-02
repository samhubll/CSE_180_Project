# Independent stop/action observations

The separate [odometry analysis](../odometry-validation.md) is an offline
C++17 JSON/math tool. Its `odometry_analysis` target has no ROS dependencies;
it never publishes, queries a model, changes parameters or commands motion.
The linked notes retain the predeclared baseline limits, measured failures,
short native overlap, source-contract failures and exact reproduction commands.

`stop_action_collector` is a C++ observer for cancellation and stop evidence.
It creates subscriptions only: no topic publishers, services, motion goals,
model queries or Gazebo truth access. ROS parameter services/events and rosout
are disabled. `COLCON_IGNORE` keeps this separate CMake tool out of normal
workspace package discovery. Its files are outside the production identity's
`search/`, `detector/` and `scripts/` inputs.

Build it from the project in the course container; the build does not start a
ROS node or touch the simulator:

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools --target stop_action_collector -j2
cmake --build /tmp/cse180-validation-tools --target cancel_mission -j2
```

Start the collector **before** the tested action. Choose a new output path and
lock the expected action/terminal outcome before execution. For an owned
mission cancelled while its first navigation action is executing:

```bash
identity=$(ruby scripts/acceptance-results.rb --identity)
case_dir="$CSE180_PROJECT_ROOT/setup-logs/final/cancel-observation-01"
mkdir -p "$case_dir"
setsid /tmp/cse180-validation-tools/stop_action_collector --ros-args \
  -p use_sim_time:=true -p start_type_description_service:=false \
  -p source_identity:="$identity" -p expected_action:=navigate \
  -p expected_terminal:=canceled -p expected_mission_status:=cancelled \
  -p duration_wall_sec:=45.0 -p minimum_zero_sim_sec:=3.0 \
  -p output_path:="$case_dir/stop-actions.json" \
  >"$case_dir/stop-actions.log" 2>&1 &
collector_pid=$!
```

Wait for its clock-capture message, then begin the separate actual mission.
The collector prints the selected newly EXECUTING goal's UUID. Cancel only
the owned mission while that action is still executing, using the actual
mission's cancellation service or SIGINT/SIGTERM. Keep Gazebo and this
collector running afterward for at least three **simulated** seconds of
stopped odometry. A wall sleep alone does not prove that interval. Let the
collector finish its bounded capture and preserve its exit status:

```bash
set +e
wait "$collector_pid"
collector_rc=$?
set -e
printf 'Stop/action observer exit: %s\n' "$collector_rc"
```

Use `expected_action:=spin` for a separately declared spin-cancellation case.
The first newly EXECUTING goal on the chosen channel is selected; a goal
already running before this capture's first ROS clock cannot pass. An explicit
known `expected_goal_uuid` may be supplied as 32 lowercase hex digits. Goal
ownership still requires the scenario's single-controller precondition; status
messages do not identify the client which sent a goal. Do not reinterpret an
earlier succeeded goal as the intended cancelled goal after seeing results.

The six observed topics are:

- `/navigate_to_pose/_action/status` and `/spin/_action/status`,
  `action_msgs/msg/GoalStatusArray`.
- `/odom`, `nav_msgs/msg/Odometry`; `/cmd_vel`, `geometry_msgs/msg/Twist`.
- `/search/mission_status` and `/search/mission_result`, `std_msgs/msg/String`.

Action/mission/command subscriptions request reliable, **volatile** QoS so
cached old terminal status is not treated as a new execution. Odometry uses
volatile best-effort QoS, compatible with reliable or best-effort bridge
publishers. Publisher identities and offered QoS are recorded initially,
once per wall second during capture, and at the end, so short-lived mission
publishers remain recorded after exit. The collector also verifies its own
publisher and service graph entries are empty before a selected-action PASS.
ROS 2 `GoalStatusArray` has no header; the JSON records actual receipt times,
each `goal_info.stamp`, UUID and every observed status transition instead.

The selected-action/stop check requires observed EXECUTING to the declared
terminal status, the declared mission terminal result with matching production
identity, advancing simulated time without rewind, a continuous three-second
post-result stopped-odometry interval, fresh final odometry, and a zero command
observed within 250 ms of the mission result with no later nonzero command.
Odometry gates are 0.02 m/s and 0.03 rad/s, at most 0.5 simulated seconds age,
0.3 seconds source gaps and one wall second final receipt age. Command
components must be within `1e-6` of zero. All raw samples and criteria are saved.

Exit zero covers the selected observed action and stop proof. Missing messages
are **UNVERIFIED**, never evidence that no goal exists. A silent other action
channel remains UNVERIFIED even if the selected-action check passes. Every
observed EXECUTING goal must have an observed terminal state; an unobserved
channel cannot be certified by this tool. A nonzero exit requires inspecting
the actual JSON, not treating silence or an empty list as successful cleanup.

This tool does not inject the cancellation, validate person accuracy or replace
the separate full-mission, source-time TF and recovery scenarios. Preserve
the command, collector source hash, output hash, mission/action evidence and
actual post-test simulator restoration alongside the requirement matrix.

## Bounded cancellation request

`cancel_mission` is a separate validation-only C++ client of the fixed
`/search/cancel` service (`std_srvs/srv/Trigger`). It creates no goals, velocity
publishers, pose commands or truth queries. Parameter services/events, rosout
and the type-description service are disabled. It requires explicit validation
acknowledgement, simulated time, a 64-character lowercase hex production
identity and a new output path. It reserves `output_path.tmp` exclusively
before issuing any request, and publishes a complete JSON without replacing
existing evidence.

Start the independent collector before the mission as above. Confirm its
selected newly EXECUTING UUID belongs to the single owned mission, then run
this command while that action is still executing. It avoids the Python ROS
CLI import delay:

```bash
/tmp/cse180-validation-tools/cancel_mission --ros-args \
  -p use_sim_time:=true -p start_type_description_service:=false \
  -p acknowledge_validation:=true -p source_identity:="$identity" \
  -p wall_timeout_sec:=5.0 -p output_path:="$case_dir/cancel-request.json" \
  >"$case_dir/cancel-request.log" 2>&1
```

The total request deadline uses steady wall time, including clock and service
discovery waits, and cannot exceed the declared maximum of 10 seconds. Before
sending once, the client requires at least two simulated-clock progressions,
a recent clock update and exactly one discovered `/search/cancel` provider.
Clock rewind/stall, ambiguous providers, timeout and exceptions return nonzero
and record the observed reason when an evidence path has been reserved. A
service remapping is rejected. Missing clock/service does not become a
successful request. Invalid configuration or an occupied output path returns
nonzero before sending and preserves existing files.

The JSON records actual request/response wall and simulated timestamps,
clock samples, request ID, provider count, response `success`/`message`, declared
production identity, client source hash, outcome and exit code. Exit zero means
the Trigger response acknowledged the request. **It does not prove cancellation
or stopping:** the mission may already have ended, and cleanup is asynchronous.
The Trigger protocol carries no production identity; the supplied identity is
declared evidence context and must independently match the actual mission
result. The independent collector must still observe the intended goal's
terminal state, matching mission result and at least three simulated seconds
of fresh stopped odometry/zero-command evidence. Preserve all three outputs.

## Navigator clock startup diagnostic

`clock_startup_probe` investigates a worker which timed out before receiving
simulated time. It constructs the actual MRTP Navigator but calls no motion,
pose-publishing or service methods. The constructor advertises its normal
initial-pose publisher and action clients; the probe sends no messages through
them. Explicit best-effort/reliable clock subscriptions, Navigator's ROS clock
and a separate control node record receipt times and endpoint QoS.

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools --target clock_startup_probe -j2
identity=$(ruby scripts/acceptance-results.rb --identity)
# Use a new case directory. Each process has its own ROS context.
case_dir=/tmp/cse180-clock-startup-NEW
mkdir -p "$case_dir"
for trial in {1..20}; do
  timeout --signal=TERM --kill-after=3 20 \
    /tmp/cse180-validation-tools/clock_startup_probe --ros-args \
    -p use_sim_time:=true -p start_type_description_service:=false \
    -p repeats:=1 -p duration_per_repeat_wall_sec:=10.0 \
    -p persistent_navigator_executor:=false -p source_identity:="$identity" \
    -p output_path:="$case_dir/trial-$trial.json" >"$case_dir/trial-$trial.log" 2>&1
  printf '%s\n' "$?" > "$case_dir/trial-$trial.exit"
done
```

Compare a separately named run with `persistent_navigator_executor:=true`.
Exit zero means the diagnostic wrote its result; inspect
`failed_navigator_ros_clock_repeats` and each clock timeline. Discovered
publishers alone do not prove sample receipt. Explicit clock receipts with a
zero Navigator clock isolate its TimeSource path, but do not prove a thread
bug. This probe cannot establish actual action or mission success.

The retained first twenty fresh-process trials had zero zero-clock repeats;
first positive time took at most 2.950107 wall seconds. They did **not**
reproduce the earlier ten-second worker failure. See
[`clock-startup-baseline-20261201.json`](../data/clock-startup-baseline-20261201.json).

## Source-tagged history diagnostics

`environment_history_probe` copies the existing C++ environment collector and
adds bounded per-source drop records. Its original strict A4/B3 predicates,
source-header matching, depth tolerance, exact image-time TF checks, history
limits and SIGINT/SIGTERM incomplete-capture behavior remain intact. A rejected
source still makes the same strict history check fail. The tool sends no motion
goals, point/marker messages, pose commands or Gazebo requests.

Build this standalone target from the repository; it compiles the current
`search/src/perception.cpp` directly and requires no CSE180 build/install tree:

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools --target environment_history_probe -j2
```

Lock the cohort before capture. `warmup_sim_sec` defaults to the original
**0.5 simulated seconds** and permits 0–10 seconds. The cutoff is the collector's
first observed simulated clock plus that declared duration. A separate 2-second
run is a future diagnostic comparison; it cannot change an earlier failed run
or establish that all missing history came from discovery. Use a fresh file for
each run, keep the detector/search active through capture completion, and record
the production identity before either comparison:

```bash
identity=$(ruby scripts/acceptance-results.rb --identity)
case_dir="$CSE180_PROJECT_ROOT/setup-logs/final/history-NEW"
mkdir -p "$case_dir"
/tmp/cse180-validation-tools/environment_history_probe --ros-args \
  -p use_sim_time:=true -p duration_wall_sec:=60.0 -p require_motion:=true \
  -p source_identity:="$identity" -p warmup_sim_sec:=0.5 \
  -p output_path:="$case_dir/warmup-0_5.json" \
  >"$case_dir/warmup-0_5.log" 2>&1
# In a separately declared comparable run, change warmup_sim_sec to 2.0 and
# use different output/log paths. Robot motion remains separately controlled.
```

The output separates `collector_source_sha256` from the caller-supplied
`source_context_identity`/`source_identity` production fingerprint. It also hashes
the compiled perception source/header and identifies the copied baseline. A
matching production fingerprint does not mean this diagnostic is the production
binary. Record both identities and the actual command.

`rejection_records` stores at most 20,000 dropped-source decisions. Each row
contains its reason, disposition, source/arrival/decision timestamps, pending
wall duration, first received RGB/depth/odometry stamps, retained history bounds,
nearest RGB/depth stamps and exact source-time TF availability/error at the
decision. `disposition:"warmup_excluded"` and duplicate/malformed decisions are
explicitly distinguished from the existing `rejections` counter; adding records
does not change those counters or strict pass conditions. Overflow is reported
as incomplete diagnostic detail, never hidden. No latest-TF fallback is used.

Each drop also records `latest_time_tf_at_decision`: a diagnostic latest-time
`map`←optical lookup from the same buffer as the historical lookup. It records
availability, finiteness, the returned latest-common source stamp, lookup
start/completion times or the actual exception. These sequential lookups belong
to the same drop decision; they are not an atomic TF transaction. The latest
result never supplies a point or changes retry, age, warmup or A4/B3 gates.
Older collector captures without this field cannot prove the corresponding
same-buffer F4 witness.

For accepted processed images, each sample also records the full map-frame
base and optical translations and quaternions at that exact source timestamp.
These supplement the existing base xy/yaw values for checking a separately
declared 3D coverage domain, including camera height and tilt. Recording these
values does not impose a height/tilt gate, prove visibility, or change A4/B3
acceptance. Older captures without the fields cannot establish those bounds.

A source earlier than the first received stream stamp supports a discovery-gap
explanation for that source. A missing match inside retained bounds requires
further investigation; increased warmup alone does not explain it. TF errors
and nearest depth deltas distinguish missing historical transforms, missing
samples and timestamp mismatch. These are observations of this collector's
history: corroborate actual production behavior with the separate search logs.

Exit zero still requires the strict configured capture to pass. On SIGINT or
SIGTERM, retained measurements are written with `interrupted:true`, actual and
planned collection durations, `collection_completed:false`, `pass:false` and a
nonzero exit. A4/B3 measurements from an interrupted capture do not certify the
requested full observation. This tool does not validate truth accuracy, GUI
rendering, full-route completion or coverage.

## Search-only localization-epoch fault

Portable, explicitly **UNRUN** orchestration candidates for F1–F7, including
the separate historical-TF diagnostic, are documented in
[fault-cases/README.md](fault-cases/README.md). Their syntax checks are not
fault-handling acceptance.

`tf_epoch_fault` is an explicit validation relay. It forwards the real global
`/tf` to **`/validation/epoch_tf` with reliable, volatile QoS**. Only the tested
search process remaps its dynamic TF input; Nav2, Navigator, AMCL, the global
TF stream and `/tf_static` keep their ordinary inputs. No robot/person pose,
initial pose, goal, detector output or Gazebo truth is published or read.

The relay begins unchanged. It arms only after a newly received volatile
`/search/mission_status` from the sole verified `/search` publisher reports at
least one completed view and `heading>0` in an active scanning/turning phase.
Then the first valid **actual AMCL publisher GID** `map`→`odom` transform starts
a fixed **2-wall-second** window. During that window only its x translation is
offset by **+0.8 m**; original source stamps, rotations and other transforms
are preserved. Ordinary forwarding resumes afterward. Success of the fixture
requires an actual changed transform and a subsequent verified unchanged AMCL
transform. It does not mean the mission handled the fault successfully, and
the arming status alone does not guarantee an action is already executing.

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools --target tf_epoch_fault -j1
identity=$(ruby scripts/acceptance-results.rb --identity)
case_dir="$CSE180_PROJECT_ROOT/setup-logs/final/epoch-fault-NEW"
mkdir -p "$case_dir"
# Start before the separately owned fresh mission. All paths must be new.
/tmp/cse180-validation-tools/tf_epoch_fault --ros-args \
  -p use_sim_time:=true -p acknowledge_validation:=true \
  -p source_identity:="$identity" -p duration_wall_sec:=180.0 \
  -p output_path:="$case_dir/fixture.json" >"$case_dir/fixture.log" 2>&1 &
fixture_pid=$!
# Separate mission command, using the regular real detector and ordinary route:
if bash scripts/run-mission.sh smoke "$case_dir/mission.json" \
  -p smoke_waypoints:=2 -r /tf:=/validation/epoch_tf \
  >"$case_dir/mission-wrapper.log" 2>&1; then mission_rc=0; else mission_rc=$?; fi
if wait "$fixture_pid"; then fixture_rc=0; else fixture_rc=$?; fi
printf '%s\n' "$mission_rc" >"$case_dir/mission.exit"
printf '%s\n' "$fixture_rc" >"$case_dir/fixture.exit"
```

Predeclare the test and run with one controller and no competing TF relay.
The context identity is caller supplied and must independently match the real
mission result; the fixture logs its own source hash separately. Its fixed
topics cannot be remapped. The total wall deadline is configurable within
10–180 seconds (default 60), with clock-startup/stall bounds; choose enough time
for actual wrapper readiness and the first completed view before execution.
Missing clock, ambiguity, absent AMCL transforms, or no trigger yields incomplete
fixture evidence. SIGINT/SIGTERM preserve partial JSON and return nonzero;
`injection_observed` stays false unless a transform actually changed. Exceptions
after construction also retain partial evidence where the output is writable.
Input messages require positive source times, nonempty distinct frames and
finite translations/unit quaternions. Invalid messages are counted and rejected.
Injected samples (maximum 200), publisher GID/type, qualifying status, original/
modified transforms and source/receipt/window times are retained. No system-time
or latest-transform substitute is manufactured.

Record handling independently: exact compared transforms/current odom reference,
correction exceeding 0.5 m, invalidated home epoch, no false view completion,
owned worker/goal termination and fresh stopped odometry. To test clearing
positive tracks, first arrange and **observe** at least one real confirmed
person in the fresh mission; an empty southern scan cannot prove that behavior.
Retain the pre-fault people archive and reset/empty-marker evidence. Start the
independent action/stop collector before the mission and choose its expected
goal outcome before injection. Afterward stop the relay, remove the search-only
remap, verify ordinary TF/localization and repeat an ordinary scan. No change to
AMCL/global TF is required to restore this fixture. This epoch-jump case does
not replace the separate high-covariance or historical-TF scenarios.

## Independent odometry capture

`odom_capture` records `/odom` and the simulated clock without subscribing to TF
or Gazebo truth. It creates no publishers or services. Build only this standalone
target; a production workspace rebuild is unnecessary:

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools --target odom_capture -j1
identity=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-validation-tools/odom_capture --ros-args \
  -p use_sim_time:=true -p source_identity:="$identity" \
  -p duration_wall_sec:=120.0 -p output_path:=/tmp/NEW-odom-capture.json \
  >/tmp/NEW-odom-capture.log 2>&1
```

Use a new path and separately controlled Gazebo-only movement. The log announces
when progressing simulated time and valid odometry have arrived; wait for that
before starting a measurement maneuver. The total capture duration includes
startup and is bounded to 3–600 wall seconds (default 120).

Each retained row records the actual source stamp plus raw seconds/nanoseconds,
header/child frames, position XYZ, quaternion XYZW, linear/angular twist XYZ,
receipt ROS clock, steady elapsed wall seconds and Unix receipt nanoseconds.
Unix time is diagnostic receipt metadata; it never replaces a simulation source
stamp. Validation checks finite values, positive stamps, `odom`/`base_link` frames
and unit quaternions within 0.01 squared-norm tolerance. Malformed rows are kept
with `valid:false` and explicit counters; nonfinite values remain distinguishable
as `"NaN"`, `"+Inf"` or `"-Inf"`. Duplicate/reordered sources and unavailable arrival
clock values are reported separately. At most 60,000 rows are retained; overflow
is counted and prevents a complete successful recording check.

SIGINT/SIGTERM keep the ROS context alive through JSON finalization and produce
`interrupted:true`, `collection_completed:false`, `pass:false` and nonzero exit.
The source context is supplied by the caller; the recorder's compiled source hash
is separate. Exit zero checks recording/input integrity, not odometry accuracy,
AMCL calibration or mission success. Independently capture physical simulation
poses, align their **simulated source times**, account for the initial coordinate
offset/rotation, and measure translation/rotation errors before proposing AMCL
motion-noise changes. Never feed validation truth into production localization.

## Compact native physical-pose capture

`native_pose_capture` is a **validation-only** C++ subscriber to native Gazebo
`/world/warehouse/pose/info` plus the ROS simulated clock. It streams **only the
exact root model `turtlebot4`**, not similarly named links or the entire scene.
It creates no application publishers, motion clients or truth-seeding services.
Its JSONL preserves actual integer native header stamps, ID, XYZ and quaternion;
the existing offline `odometry_analysis` accepts the same `header`/`pose` schema.
Receipt clock/wall fields are additional diagnostics, never replacement stamps.

Build this standalone target; no production workspace build is needed:

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools -B /tmp/cse180-native-pose-tools-20261202 \
  -DCMAKE_BUILD_TYPE=Release
nice -n 15 cmake --build /tmp/cse180-native-pose-tools-20261202 \
  --target native_pose_capture -j1
/tmp/cse180-native-pose-tools-20261202/native_pose_capture --self-test
```

The self-test branch runs **before ROS initialization or creation of a native
transport node**. It exercises exact-name selection, integer/overflow stamps,
finite/unit poses, duplicate and reversed sources, changed IDs, bounded-output
arithmetic, new-file refusal, actual SHA256 and matching terminal mission input.
These are offline input checks, not runtime or Gazebo acceptance.

Arm before separately controlled Gazebo-only motion. All paths below must be
new; the optional mission result must **not yet exist**:

```bash
identity=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-native-pose-tools-20261202/native_pose_capture --ros-args \
  -p use_sim_time:=true -p acknowledge_gazebo_validation:=true \
  -p source_identity:="$identity" \
  -p output_path:=/tmp/NEW-native-poses.jsonl \
  -p metadata_path:=/tmp/NEW-native-poses.meta.json \
  -p mission_result_path:=/tmp/NEW-mission.json \
  -p duration_wall_sec:=21600.0 \
  >/tmp/NEW-native-poses.log 2>&1 &
```

Wait for `Capture ready: clock progressing and valid native turtlebot4 received.`
before starting the mission. Startup native messages arriving before a positive
ROS simulated clock are counted and ignored; they cannot earn readiness or
replace source stamps. Every later valid distinct source is retained without
subsampling. Identical duplicates, including opposite-sign equivalent
quaternions, are counted and omitted. A conflicting duplicate, source/clock
rewind, changed root ID, malformed/nonfinite/nonunit pose or native/ROS clock
epoch difference exceeding **5 simulated seconds** fails recording. That loose
epoch guard is not a localization latency or accuracy criterion.

Duration includes startup: **3–21,600 wall seconds**, default 21,600 (six hours).
Default limits are **8,000,000 records /2,147,483,648 output bytes**; parameters
`maximum_samples` and `maximum_output_bytes` permit at most 10,000,000 records
and 4,294,967,296 bytes. Memory does not grow with the number of poses. Reaching
either budget fails rather than silently truncating a successful recording.
Actual size is reported; no unmeasured six-hour file-size promise is made.

With `mission_result_path` set, the collector waits for schema1, a matching
production `source_identity`, mode `full`/`smoke`, status `completed`/`failed`,
and integer start/end stamps after capture arming. It finishes normally only
after native samples cover that mission interval, including its end stamp.
The post-terminal tail wait is bounded to three wall seconds. A failed mission
can have a complete **recording-only** check; `mission_status` is preserved and
`mission_pass_claimed` is always false. An absent/stale/mismatched result cannot
earn a complete successful mission recording. Without this parameter, normal
finish occurs at the declared duration and implies no mission coverage.

The JSONL streams to its final new filename; analyze only after the separate
metadata is finalized, or label any partial analysis explicitly. Metadata uses
an exclusive temporary file and atomic final rename. It includes compiled
collector source SHA, actual binary/output SHA256, caller production context
(a separate identity), actual byte/sample counts, source bounds/gaps, duplicate
and rejection reasons, clock/readiness state and mission-interval coverage.
Recent native/ROS-clock progress is required at normal finish. SIGINT/SIGTERM
preserve partial data and finalize `interrupted:true`,
`collection_completed:false`, `pass:false`, with nonzero exit. SIGKILL cannot
finalize metadata; a missing finalized sidecar proves no successful recording.

Before relying on a full-mission capture, the simulator owner should run a
short declared recording to a new path, inspect exact root selection/stamps
and metadata hashes, and feed its JSONL to the unchanged offline analyzer.
Exercise SIGINT on a separate partial capture and verify its nonpassing
sidecar. These live checks remain required; building/self-tests do not replace
them. Keep native truth exclusively in validation files, never in production
TF, pose initializers, detections, waypoints or counts.
