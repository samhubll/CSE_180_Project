# Failure-handling protocol

These are predeclared tests for the final implementation, not recorded PASS
results. Run them after building the frozen configuration, with one owner of
the Gazebo simulator. Save every failed attempt as well as successful repeats.
The fixtures are independent validation code; normal `mission_mode=full`
receives no test goal, person truth or expected count.

Every scenario records the source identity, actual injection command and
onset/removal times, mission events/result, cancellation outcome, fresh stopped
odometry and owned-process cleanup. A stopped simulator alone is not proof
that an action or velocity command was cancelled. After restoring the fault,
observe fresh zero-speed odometry and repeat the affected ordinary transit or
view. A failed required view or home return must never produce `completed`.

## Fixed pass conditions

Use the thresholds in [mission-validation.md](mission-validation.md). The
normal clock watchdog is 3 wall seconds, input age limit 5 simulated seconds,
health-failure grace 0.5 wall seconds, readiness timeout 90 wall seconds,
view timeout 20 wall seconds and at most two action attempts. Failure fixtures
may use a **predeclared shorter** action/readiness timeout to bound the test;
record that configuration and do not present it as the full mission profile.

Failure-handling PASS requires an actually injected loss, bounded explicit
`failed`/`cancelled` result, no false view credit or mission success, effective
action/worker cancellation, and fresh observed stopped motion. Missing inputs
before startup are separate readiness tests; they cannot replace every active
mission interruption. A fixture exiting zero means it injected its fault, not
that the mission handled it correctly.

| Scenario | Injection | Required observed response |
| --- | --- | --- |
| `temporary-obstacle` | Independent static box across the upcoming first-to-second aisle transit, after home is recorded | Actual avoidance/replanning or bounded explicit incomplete result, no false view credit; verify removal and a successful ordinary recovery transit. |
| `failure-unreachable` | Explicit acknowledged smoke-only goal outside the map | Rejected/aborted or wall-timed-out action, bounded retries and incomplete result; no visited-view or home-success claim. |
| `failure-detector` | Suspend the owned real detector during an active scan | Missing fresh processed images prevent view completion; cancel/stop with explicit incomplete result, then recover after resuming the detector. |
| `failure-depth` | Suspend only the ROS depth bridge during an active scan | No latest/unmatched depth substitution; delayed eligible old images may finish normally, but new unmatched sources cannot become points or view credit. Stale health eventually fails safely. |
| `failure-tf` | Search-only missing-TF remap, plus an actual unavailable historical-image input case | Bounded readiness/processing rejection, no latest-TF substitution and no fabricated map points. Record whether the test removed the entire chain or only historical availability. |
| `failure-clock` | Pause Gazebo while an action/view is active | Real wall watchdog acts despite the paused clock; no false success. Resume and verify fresh stopped odometry and no remaining goal. |
| `failure-localization` | Explicit C++ uncertainty fixture copies an actual AMCL pose and injects covariance 100 | Active mission immediately rejects uncertain localization, invalidates view evidence and stops/fails. No truth-based repair or hidden initial pose. |
| `failure-cancel` | Cancellation service and separate Ctrl+C run | Explicit cancelled/incomplete result, bounded owned worker/goal cleanup, zero motion and repeatable clean startup. |

## Common setup and evidence

```bash
bash scripts/project.sh build
source scripts/ros-env.bash
identity=$(ruby scripts/acceptance-results.rb --identity)
fault_dir="$CSE180_PROJECT_ROOT/setup-logs/final/faults/run-01"
mkdir -p "$fault_dir"
ros2 node list
ros2 topic info /amcl_pose --verbose
ros2 topic echo /amcl_pose --once
```

Use a new directory/mission-output path for each run. Confirm the warehouse,
one detector and one search mission are the only intended publishers/goals.
Capture shell stdout/stderr and the mission's adjacent `.events.jsonl` and
action JSON files. Observe `/search/mission_status` before injecting an active fault:

```bash
ros2 topic echo /search/mission_status
```

For quick stationary fault scenarios, independently record a legitimate map
pose and use it as a test goal in **smoke mode only**. Set `test_goal` to the
recorded finite `[x,y,yaw]` array from AMCL/map TF, never Gazebo robot truth.
This changes only the validation goal; the mission still records its actual
localized home independently. Root's ordinary smoke subset can also be used.

```bash
ros2 run search search --ros-args -p use_sim_time:=true \
  -p mission_mode:=smoke -p acknowledge_validation:=true \
  -p validation_goal_override:="$test_goal" \
  -p mission_output:="$fault_dir/mission.json" -p log_measurements:=true
```

Normal full mode rejects a nonempty `validation_goal_override`, even if the
acknowledgement is supplied. It always executes the compiled warehouse route.

## Temporary obstacle: preregistered first-to-second transit

The independent helper [temporary-obstacle.sh](../scripts/temporary-obstacle.sh)
uses one fixed model, **`Validation temporary transit barrier`**. Before its
first live test, the fixture is fixed as a **0.4 × 6.0 × 1.0 m** static box,
centered at warehouse world/map **(2.3, -15.8, 0.5) m**, yaw **0 rad**. Its
footprint is x=2.1–2.5 m, y=-18.8–-12.8 m; its base is at z=0. The first two
compiled route centers are (0.665, -16.045) and (3.875, -15.655) m. This
map/route-only placement crosses their direct eastward aisle transit while
leaving the first robot viewpoint clear, including its 0.25 m position gate.
It does not use person positions, force a route change in production, or
guarantee a detour exists. Confirm actual floor placement and robot clearance
before interpreting the live test; native fixture placement alone does not
prove costmap observation or collision avoidance.

Use a fresh two-stop smoke run, with the **60 wall-second navigation timeout
and two attempts declared here before execution**. This shorter failure-test
profile is not the normal full-mission profile. In the mission terminal:

```bash
bash scripts/run-mission.sh smoke "$fault_dir/obstacle.json" \
  -p smoke_waypoints:=2 -p goal_wall_timeout_sec:=60.0 -p max_action_attempts:=2
```

In the independent fixture terminal, observe `/search/mission_status`. Spawn
only after home has been recorded and the first waypoint is actually scanning,
before the first-to-second transit. Save the status/event at insertion so a
late spawn cannot be presented as an upcoming-transit test:

```bash
trap 'bash "$CSE180_PROJECT_ROOT/scripts/temporary-obstacle.sh" --remove' EXIT
date -u '+spawn command UTC %Y-%m-%dT%H:%M:%SZ' >"$fault_dir/obstacle-onset.txt"
bash scripts/temporary-obstacle.sh --spawn >"$fault_dir/obstacle-spawn.log" 2>&1
# Observe the actual transit/result; retain costmap/laser, action and motion evidence.
# After the mission reaches its bounded terminal result:
date -u '+remove command UTC %Y-%m-%dT%H:%M:%SZ' >"$fault_dir/obstacle-removal.txt"
bash scripts/temporary-obstacle.sh --remove >"$fault_dir/obstacle-remove.log" 2>&1
trap - EXIT
# With fresh stopped odometry and no owned goals remaining, repeat the ordinary path.
bash scripts/run-mission.sh smoke "$fault_dir/obstacle-recovery.json" \
  -p smoke_waypoints:=2
```

The helper submits an inline SDF with collision and visual box geometry; it
downloads no model and calls no ROS goal, velocity, TF or localization API.
`EntityFactory` uses the exact name and `allow_renaming:false`. Each mutation
retains a unique `setup-logs/fixtures/*-temporary-obstacle-*` directory with
the fixed plan, SDF/request, UTC command, actual Boolean service reply and
native before/after pose snapshots through `scenario-fixture.sh --snapshot`.
The service has a 12 wall-second outer bound / 5-second request timeout;
eight bounded native observations verify exact-name presence or absence and
pose within 0.01 m / 0.01 rad. A true reply without native insertion fails.
The helper's ownership ledger records the observed native ID; removal refuses
an unowned or replaced model with the same name. A pending acknowledged create
with no native model can be cleared with `--remove`; a present unowned model
requires explicit investigation, not deletion by name. The helper does not
silently remove the barrier on successful spawn; cleanup is explicit above.

Report actual action outcomes, achieved trajectory and whether the obstacle
appeared in the local costmap. Avoidance/replanning requires observed motion
around the actual obstacle, not a computed path alone. Alternatively, a bounded
explicit failure must retain incomplete route/view status and cancellation /
stopped-motion evidence. Verify native removal, then require successful actual
recovery transit; a passing helper exit is never mission PASS evidence.

Before live use, Bash syntax and nine synthetic-only cases passed in a private
`/tmp/cse180-obstacle-offline-*` copy with ROS sourcing disabled and both native
snapshots and Gazebo services replaced by stubs. They checked spawn/removal,
already-absent cleanup, duplicate-name refusal, unowned/replaced-ID refusal,
false acknowledgement, acknowledged-but-absent insertion and pending-entry
recovery. The static SDF dimensions and exact-name request were inspected.
These checks establish helper mechanics only; live insertion, sensor/costmap
observation, obstacle handling and recovery remain required observations.

## Unreachable goal

The following deliberately invalid map goal is a validation fixture, not a
route waypoint or person location. Its 10-second action timeout is declared
before execution; use normal full-mission timeouts in full runs.

```bash
ros2 run search search --ros-args -p use_sim_time:=true \
  -p mission_mode:=smoke -p acknowledge_validation:=true \
  -p validation_goal_override:='[1000.0,1000.0,0.0]' \
  -p goal_wall_timeout_sec:=10.0 -p max_action_attempts:=2 \
  -p mission_output:="$fault_dir/unreachable.json" -p log_measurements:=true
```

Check actual action outcomes and achieved motion; a planner path is never
accepted as transit success. Failed/rejected/timed-out outcomes remain
distinguishable in the action/event records.

## Detector and depth interruptions

Identify the exact **owned** PID from the launch/process audit before sending
signals; do not use an unrestricted `pkill` against unrelated processes. Set
`detector_pid` or `depth_bridge_pid` from that audit and save its full command.
Use a shell exit trap to resume the same process even if the test aborts.

```bash
# Inject only AFTER the mission has recorded home and started its view/action.
trap 'kill -CONT "$detector_pid" 2>/dev/null || true' EXIT
kill -STOP "$detector_pid"
# Observe the actual bounded failure/result and fresh stopped odometry.
kill -CONT "$detector_pid"
trap - EXIT
```

For the depth test, apply the same STOP/CONT protocol to the specific
`ros_gz_image` bridge whose argument is `/rgbd_camera/depth_image`; RGB,
clock and the native simulation continue running. Save topic-rate/source
evidence to establish which stream was actually lost. Fresh new RGB sources
without matching depth cannot be localized. Restore the bridge and repeat
an ordinary successful scan from a fresh mission.

## TF availability

A readiness fixture can remap the **search process only** away from dynamic
TF. Do not stop the shared simulator or robot-state publishers as a shortcut:

```bash
ros2 run search search --ros-args -p use_sim_time:=true \
  -p mission_mode:=smoke -p smoke_waypoints:=1 \
  -p readiness_wall_timeout_sec:=12.0 -r /tf:=/validation/no_dynamic_tf \
  -p mission_output:="$fault_dir/missing-tf.json" -p log_measurements:=true
```

This checks a missing dynamic chain, not the stronger case where latest TF
exists but the image's historical transform does not. Keep that scope explicit.
For historical availability, retain actual source-tagged rejection evidence
from a fresh TF buffer receiving older real detector images, and the focused
C++ timestamp/transform tests. Do not fabricate source headers, silently
substitute latest TF, or label a missing-chain readiness check as a moving
historical-only interruption. A required unexercised case stays pending.

## Clock stall

Pause only through Gazebo's world-control service; trap unpause so the fixture
cannot leave the environment permanently paused. Run it after an actual action
or view starts, and allow more than the 3-second wall watchdog interval:

```bash
trap 'gz service -s /world/warehouse/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req "pause:false" >/dev/null' EXIT
gz service -s /world/warehouse/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause:true'
sleep 6
gz service -s /world/warehouse/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause:false'
trap - EXIT
```

Verify the actual service result and lack of clock progression. After resuming,
observe fresh stopped odometry and inspect active Nav2 goals/processes. A
stale zero-speed sample while the simulator was paused is insufficient proof.

## Localization uncertainty

`validation_fault` is a separate C++ executable that requires explicit mode,
acknowledgement, simulated time and a finite duration. It acquires a legitimate
fresh finite pose from the configured AMCL publisher, verifies publisher GID
against that node, and verifies clock progression within 15 wall seconds.
It then drops its source subscriber, copies the pose **without changing its
position/orientation**, and publishes high covariance on the actual AMCL pose
topic for the bounded wall duration. It never publishes `/initialpose`, TF,
person points, navigation goals or velocities, and reads no Gazebo truth.

During an active mission with home already recorded:

```bash
ros2 run search validation_fault --ros-args -p use_sim_time:=true \
  -p acknowledge_validation:=true -p mode:=uncertain_localization \
  -p duration_wall_sec:=2.0 -p amcl_topic:=/amcl_pose -p amcl_source_node:=amcl \
  -p source_identity:="$identity" -p output_path:="$fault_dir/localization-fixture.json"
```

The injected xy/yaw diagonal covariance is 100; original source pose/covariance,
publisher, acquisition times, injected stamps and message count are recorded.
There are temporarily two publishers by design. Zero fixture exit means
`fault_injected` only. The required mission response is independently observed
`invalid_or_uncertain_amcl` failure/cancellation and stopped motion, followed
by cleanup and a fresh ordinary AMCL update/restart. Do not reuse an injected
pose as a production initialization/recovery pose.

The fixture rejects missing acknowledgement, wrong mode, wall time, absent
clock or missing/uncertain legitimate source. It bounds publication to at most
10 wall seconds, with at most 15 seconds acquisition and 3 seconds subscriber
discovery. Exiting releases its owned publisher; verify graph cleanup and an
ordinary legitimate AMCL update before the next scenario. A localization jump
is a separate epoch-handling test; the uncertainty fixture alone does not
certify discontinuity recovery.

## Cancellation and shutdown

Exercise the explicit service while the mission has an active worker:

```bash
ros2 service call /search/cancel std_srvs/srv/Trigger '{}'
```

Also test Ctrl+C separately against the owned search process while moving.
Record cancellation acknowledgement, final status/reason, worker reaping,
Nav2 goal cancellation and stopped odometry. Restart normally and confirm
there are no duplicate `search`/`navigator` processes, competing goals or
double-executor errors. Restore detector/bridge processes, unpause the world
and remove temporary obstacle/fault fixtures before any full scored run.

Populate the corresponding F1–F7 evidence records only from observed outcomes.
The final acceptance suite must continue to return nonzero while any required
failure scenario or cleanup observation is failing, blocked or pending.
