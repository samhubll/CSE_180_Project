# Native recorder v2: cancelled mission intervals

The independent C++ native-pose recorder now accepts the Search terminal status
`cancelled`, alongside `completed` and `failed`. This is a recording-protocol fix:
**a valid cancelled recording is not a successful mission**. Metadata retains
schema 1, adds `collector_protocol_version:2`, and keeps
`mission_pass_claimed:false`. Live v2 cancellation validation is **UNRUN** in this
packet; a new actual capture is required.

The failed v1 recording at
`/tmp/cse180-validation/20261202-stable-goal-02/trial-01` reported
`invalid_or_stale_mission_interval`, exit 1, `collection_completed:false` and
`recording_checks_pass:false`. Its mission result was a genuine `cancelled`
`b8771260…` result. V1's parser allowed only completed/failed, so it rejected that
status before recording the terminal interval.

An independent audit verifies **34,352** finite, increasing, exact `turtlebot4`
rows from 71.073–617.922 simulated seconds, maximum gap 24 ms, with raw bytes/hash
matching the original metadata. The source span covers the recorded mission
interval 119.238–617.919 s. These raw facts do **not** change the old failed
metadata, exit or `mission_interval_covered:false` field. No old outcome is
reinterpreted under v2.

Only accepted terminal classification changed. Identity/schema/integer-time
checks, supported full/smoke modes, start≥armed source and end>start remain.
Ready/progressing simulated clock, native freshness, matching interval and native
tail, exact canonical model, finite geometry, monotonic native source times,
exclusive NEW paths, budgets and interruption failures are unchanged. Unsupported
statuses—including `running` and `canceled`—still fail; Search JSON uses
`cancelled`, unlike the action-status spelling.

The standalone configure/build/self-test exited zero. **47 assertions passed**
without ROS or native transport initialization: the original 34 checks plus 13
cancelled smoke/full, armed-boundary, wrong-CI, stale/backward/zero/fractional-time,
bad-schema/mode and unsupported-status cases. These synthetic checks do not prove
the live attached-cancellation path. No original workspace build was performed.

The tested candidate was promoted byte-for-byte only after those checks.
Active source SHA-256:
`e84b8a6e0c76e8f66785c25261ef9fdb0a995e0ae148bc5897290448b257351f`.
New binary: `/tmp/cse180-native-capture-v2-20261202/build/native_pose_capture`,
SHA-256 `a37dea4a333244b44e562dacd84c75e184550b04aacd7e9f5d3e5d86cd8cd0b6`.
The exact v1 source is archived at
[archive/native_pose_capture-89dafe6601ffaeab4bc89022d2baf7b44c50a2f993c8aec8d255c24a18eb6c97.cpp](archive/native_pose_capture-89dafe6601ffaeab4bc89022d2baf7b44c50a2f993c8aec8d255c24a18eb6c97.cpp).
Its SHA remains `89dafe6601ffaeab4bc89022d2baf7b44c50a2f993c8aec8d255c24a18eb6c97`;
the old `01366c37…` binary and historical flags remain unchanged.
`/tmp/cse180-native-capture-v2-20261202/offline-evidence.json` pins source, archive,
old/new binaries, build recipe/logs, 47-check output and the raw historical audit.

To reproduce offline in a NEW standalone build directory:

```bash
source scripts/ros-env.bash
native_build=/tmp/cse180-native-capture-v2-repro
cmake -S docs/validation-tools -B "$native_build"
nice -n 10 cmake --build "$native_build" --target native_pose_capture -j1
"$native_build/native_pose_capture" --self-test
```

This builds validation tooling, not the original workspace. For the next actual
check, the simulator owner should arm v2 to NEW native/metadata/result paths with
`use_sim_time:=true`, validation acknowledgment and the actual built source CID.
After recorder readiness, create a genuine short Search cancellation and retain
native source coverage through its terminal time; recorder testing needs no
independent robot movement. Verify new protocol 2/source/binary, `mission_status:"cancelled"`, interval/hash/row integrity and exit separately from the unsuccessful
mission. Do not rewrite an old result or assume retrospective interval coverage
is a collector PASS. No native truth is published, used to seed localization or
supplied to goal/detection logic. Production CI paths and gates were not changed.
