# Independent stop/action observations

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
