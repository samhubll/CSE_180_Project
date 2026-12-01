# F4 historical-TF candidates — UNRUN

These portable repository candidates have not executed a live case. Bash/Ruby
syntax checks are the only completed checks; they are not handling acceptance.
No acceptance record or PASS is created. See [STATUS.md](STATUS.md).

The runners derive their repository root from their location, source
`scripts/ros-env.bash`, and resolve helper files beside themselves. Set
`CSE180_VALIDATION_TOOLS_DIR` to an absolute C++ diagnostic build directory if
it differs from `/tmp/cse180-validation-tools`. Each case retains an actual
read-only AMCL parameter snapshot or an explicit failed-query record before
starting observers/search. No AMCL parameter is changed.

Root first uses its separate supervised validation motion/cancellation to leave
one real person visibly detectable while the robot is legitimately stationary.
This runner sends no motion, initial pose, truth-based localization or person
placement commands. Keep the existing separately owned real detector running
with confidence0.5/CPU1/640/2Hz. Stop other search nodes, relays and motion goals.

## Checked executable/API

Installed `/opt/ros/jazzy/share/topic_tools/package.xml` identifies version1.3.4.
The installed native ELF `/opt/ros/jazzy/lib/topic_tools/relay` links to
`librelay_node.so`; it is not the Python `relay_field` or `transform` program.
Its installed `launch/relay.launch` uses `input_topic` and `output_topic`.
The matching official [relay source, tag1.3.4](https://raw.githubusercontent.com/ros-tooling/topic_tools/1.3.4/topic_tools/src/relay_node.cpp)
confirms those parameters, `lazy`, and forwarding serialized messages without
editing their contents. The [matching base-node source](https://raw.githubusercontent.com/ros-tooling/topic_tools/1.3.4/topic_tools/src/tool_base_node.cpp)
shows publisher QoS overrides are explicitly declared and used. Default QoS
adapts to source publishers, so the candidate requests its required publisher
profile explicitly and checks actual rosbag offered-QoS metadata afterward:

```bash
/opt/ros/jazzy/lib/topic_tools/relay --ros-args \
  -r __node:=late_tf_relay -p use_sim_time:=true \
  -p input_topic:=/tf -p output_topic:=/validation/late_tf -p lazy:=false \
  -p qos_overrides./validation/late_tf.publisher.reliability:=reliable \
  -p qos_overrides./validation/late_tf.publisher.durability:=volatile \
  -p qos_overrides./validation/late_tf.publisher.history:=keep_last \
  -p qos_overrides./validation/late_tf.publisher.depth:=100
```

Volatile output prevents retained old dynamic samples from being supplied as
history. It does NOT prove every forwarded transform's own timestamp is newer
than a selected image. The raw timestamps must establish that distinction.
AMCL can stamp map->odom ahead of the current simulated clock; starting the relay
is not the same event as having a usable latest common chain.

The scripts use installed C++ `environment_history_probe`, project C++ search,
C++ topic_tools relay and native C++ rosbag2_transport recording. The installed
`ros2 bag` CLI only launches/wraps that C++ recorder; no Python sensor collector
is introduced. Its installed `ros2bag/verb/record.py` supports `--use-sim-time`,
`--storage sqlite3`, `--topics` and `--qos-profile-overrides-path`.

## Historical case

```bash
bash docs/validation-tools/fault-cases/F4-historical.sh \
  --acknowledge-stationary-visible-person \
  /tmp/cse180-fault-runs/historical-tf-01 \
  /tmp/cse180-fault-runs/detector-owner-01
```

Both directories must match the reviewed frozen production identity; the case
directory must be new. Existing search/known relay processes are refused.
Root must also verify no unknown publisher is already using the isolated late
TF topic; a process-name guard alone cannot certify the complete ROS graph.

Actual stages:

1. Start a native C++ SQLite rosbag recording. Wait for its actual listening/
   detection-topic subscription log, not an assumed startup sleep. Record
   `/clock`, original `/tf`, isolated `/validation/late_tf`, normal `/tf_static`,
   real RGB/depth/calibration/detections, markers, odometry and AMCL. Record
   transient-local static TF and markers with their explicit subscription QoS.
2. Start two independent C++ history collectors with warmup0 and the SAME
   search-only `/tf:=/validation/late_tf` remap. Static TF stays normal.
3. Start fresh C++ search in `mission_mode=perception`, confidence0.5 and
   source-tagged measurement logging, with only its dynamic TF remapped.
4. Observe six actual NEW positive detector PERFORMANCE source stamps.
   Terminate the prephase C++ collector with TERM so it preserves its received
   actual positive arrays/header/depth/TF decisions. Its result MUST remain
   interrupted/incomplete/nonpassing. Before starting any relay, independently
   require at least two nonempty arrays with exact RGB source headers, <=20ms
   depth match, unavailable source-time TF, absent dynamic map/odom chain and
   the normally received static optical mount. Performance logs alone do not
   satisfy this prerequisite.
5. Start the C++ relay with the explicit volatile/reliable output profile.
   Keep the continuous collector alive across this transition. Do not replay,
   edit, restamp or synthesize images/detections/depth/TF.
6. Wait for actual later finite search localizations on at least two distinct
   new source stamps and an actual confirmed stable ID. Also observe at least
   two actual source-tagged `unavailable_image_time_tf` rejections from the
   prephase positive sources. A timeout is retained as incomplete.
7. Preserve the continuous collector with TERM; its interrupted result remains
   incomplete/nonpassing. Stop the owned perception search/relay and gracefully
   stop the recorder with bounded **SIGTERM**, saving its actual exit status
   and metadata hash. The earlier baseline recorder ignored group SIGINT;
   SIGTERM exited zero and wrote metadata. This candidate requires exit zero
   plus actual metadata before offline inspection, without claiming this
   unrun path is validated. Never stop the persistent detector.
8. Run the OFFLINE `F4-inspect.rb bag NEW_CASE_DIRECTORY` analysis. It opens
   SQLite readonly using Ruby's standard Fiddle bindings to installed libsqlite3,
   decodes only needed standard CDR headers/TF/odom, and saves a review artifact.
   This is not a ROS node and publishes nothing.

The CDR reader is only syntax-checked so far; its actual decoding must be checked
against the retained C++ JSON and source fields on a real capture. Unsupported
encapsulation, truncated messages, nonfinite/nonunit TF and wrong serialization
fail rather than being interpreted as valid data.

## What offline inspection actually checks

- Raw actual positive Detection2DArray source stamps/frame/count, exact RGB
  headers and matched depth stamps; header values are not created by the fixture.
- Offered QoS on the isolated relay output is actually reliable/volatile.
- Retained output TF serialized-byte hashes match original input TF bytes.
- Actual dynamic edges are map->odom and odom->base_link; static frames connect
  base_link to the optical frame. A different configured chain requires a
  declared parser adjustment and rerun, not silent assumptions.
- At each candidate old C++ rejection decision, raw relayed transforms recorded
  BEFORE that decision provide a common published time domain whose lower bound
  is NEWER than the real image stamp, while its upper bound remains valid.
- The same positive old source is rejected by actual search for unavailable
  image-time TF and never appears as an accepted search observation.
- Later real positive stamps have actual matched sensor/TF collector records,
  finite search coordinates and confirmation from distinct images.
- Actual recorded odometry is stationary throughout the capture; any unexpected
  motion contradicts this stationary diagnostic.

The diagnostic collector now records `latest_time_tf_at_decision` for each
dropped-source decision. It performs a latest-time `map`←optical lookup from
the **same TF buffer** as the historical lookup and records availability,
finiteness, the returned latest-common source stamp, lookup start/completion
clock times or the actual exception. This is diagnostic only and is never used
for a person point, retry, freshness, warmup or A4/B3 acceptance. The two lookups
are sequential within the decision, not an atomic TF transaction.

The inspector requires that actual field, a finite available same-buffer result
with a common stamp newer than the rejected image, and the independent raw
published-chain-domain/search-rejection witnesses. Old collector captures that
lack this field remain unverified and cannot satisfy the exact-buffer check.
Finalization-time chain availability does not replace it. The new instrumentation
and portable F4 scenario remain **UNRUN** until measured with the newly compiled
collector identity. This candidate never writes acceptance PASS.

The analysis preserves all raw bag bytes, transform source times/receipt times,
C++ errors, search outcomes, process exit statuses and hashes. Its
`READY_FOR_ROOT_REVIEW` status means only that its declared observable checks
succeeded; absent same-buffer diagnostics or missing messages stay unverified.
The 2wallsecond diagnostic retry limit can affect overlap evidence. If the
required historical/latest overlap is absent, retain the incomplete capture and
run a newly declared attempt; do not loosen production age/TF matching or use
latest TF to make it green.

No person truth or accuracy is assumed. A later confirmed point is not by itself
a truth-accuracy measurement, and empty detections cannot stand in for this
required positive-source experiment. Raw bag files can be large and must remain
ignored/outside normal source commits.

## Separate missing-entire-chain STARTUP case

```bash
bash docs/validation-tools/fault-cases/F4-missing-chain.sh \
  --acknowledge-gazebo-validation \
  /tmp/cse180-fault-runs/missing-chain-startup-01 \
  /tmp/cse180-fault-runs/detector-owner-01
```

This uses `mission_mode=smoke`, one waypoint, an explicitly predeclared12wallsec
readiness deadline and a DIFFERENT missing dynamic topic
`/validation/f4_no_dynamic_tf`; static TF remains normal. It expects explicit
readiness failure, no recorded home/action starts and zero view credit, retaining
the partial diagnostic collector as nonpassing. Its result is separately labelled
startup-only; it does not exercise latest-existing/history-missing inputs and
cannot replace the positive historical case. Mission-reported stopped cleanup
is not independent action-cancellation evidence when no action was started.

## Files/restoration

Only newly owned search/relay/collector/recorder PIDs are signalled. These cases
never pause Gazebo, STOP a bridge/detector, move a model, publish a pose or send
a navigation goal. Exit traps preserve partial collector outputs and recorder
flush results. A process which fails to exit within its bound leaves an explicit
incomplete artifact/PID for root investigation; missing JSON never proves cleanup.
F1/F2/F3/F5/F6/F7 are documented separately in [README.md](README.md).
