# Native-pose collector validation, 2026-12-02

The validation-only C++ native recorder completed two actual Gazebo captures
and preserved a deliberately interrupted partial capture as nonpassing.
**Recording integrity PASS does not mean mission or person accuracy PASS.**
Both associated smoke missions failed; no full mission is validated here.

The [source](validation-tools/native_pose_capture.cpp) subscribes to
`/world/warehouse/pose/info` and the ROS simulated clock, selecting only the
exact root model `turtlebot4`. It preserves integer native timestamps, root ID,
position and quaternion. Native truth stays in validation files; the collector
does not publish poses, seed localization or command movement. Its compiled
source hash is `89dafe6601ffaeab4bc89022d2baf7b44c50a2f993c8aec8d255c24a18eb6c97`;
the tested binary hash is
`01366c370261e0b88d1fba611dd0d04ffa1fe7dd56158748880bf53777b5db44`.

## Actual observations

| Capture | Samples /bytes | Collector exit | Recording result | Independent mission result |
|---|---:|---:|---|---|
| `heading-handoff-live01` | 4,880 /1,729,415 | 0 | Complete; mission interval covered | **Failed, 0/16 views**, `localization_recovery_attempts_exhausted`; mission exit 1 |
| `health-replay-01` | 16,088 /5,722,818 | 0 | Complete; mission interval covered | **Failed, 8/8 views**, `localization_recovery_wall_timeout`; mission exit 1 |
| `native-interrupt-01` | 4 /1,406 | 1 | **Interrupted; incomplete; `pass:false`** | No mission attached |

The complete captures lasted **97.209** and **310.234 wall seconds**. Their
native source spans were respectively 158.892–224.604 and
805.818–1045.197 simulated seconds, with maximum adjacent gaps 21 and 24 ms.
Both ended after a matching terminal mission result and native tail, rather
than reaching the declared 900 s deadline or silently hitting a sample limit.
They ignored 51 and 50 startup messages before a positive simulated clock.

The separate interrupt test waited for actual readiness, then sent SIGINT.
It retained four rows and finalized `interrupted:true`, signal 2,
`collection_completed:false`, `recording_checks_pass:false`, exit 1. A readable
partial file therefore cannot be credited as a complete capture.

An independent offline pass checked every JSONL row: one exact model/root ID
136, strictly increasing integer stamps, finite poses and unit quaternions
within the declared tolerance. Counts, source bounds, maximum gaps, byte sizes
and raw hashes agree with all three sidecars. Maximum recorded native/arrival
clock differences were 21, 222 and 90 ms; the collector's 5 s epoch guard is
not a latency or accuracy acceptance threshold.

The [evidence JSON](data/native-capture-validation-20261202.json) pins source,
binary, CMake/README, actual drivers, sidecars and 37 raw/artifact hashes. It
keeps caller production context `66819309…` separate from collector identity.
The historical offline record predates these live tests and is retained with
its original scope. The final build exit was 0; **34 offline checks** were
independently rerun successfully with:

```bash
/tmp/cse180-native-pose-tools-20261202/native_pose_capture --self-test
```

That branch runs before ROS or native transport initialization. No simulator
commands or build were run to prepare this documentation.

## Reproduction and analyzer limits

Build/arm commands and new-path requirements are in the
[collector README](validation-tools/README.md#compact-native-physical-pose-capture).
The hashed `run.sh` files preserve each actual invocation. The two complete
runs used `use_sim_time:=true`, the explicit Gazebo-validation acknowledgement,
matching source context, new JSONL/metadata/mission paths and
`duration_wall_sec:=900.0`. Start the recorder before the separately controlled
mission and wait for its readiness message. Reusing the historical output
paths is refused. The interrupt driver used a separate new path and 30 s
duration, then SIGINT after readiness.

The exact offline format-compatibility command was rerun successfully:

```bash
case_dir=/tmp/cse180-validation/20261202-heading-handoff-live01
/tmp/cse180-global-package/odometry_analysis \
 "$case_dir/format-compatibility-manifest.json" "$case_dir/odometry.json" \
 "$case_dir/native-poses.jsonl" "$case_dir/source-poses.json" \
 /tmp/cse180-native-capture-docs-review/format-compatibility-analysis.json \
 "$case_dir/mission.json.events.jsonl"
```

Exit 0 means the schema was accepted and arithmetic completed. The manifest
was created **after capture**, so this is a posthoc compatibility check,
not a newly predeclared reliability or accuracy experiment. Only 4,825/4,880
native requests matched odometry and 122/263 source-image requests matched
native truth. Auxiliary collectors continued beyond the native mission tail.
The motion criterion and complete collector contracts failed; the analyzer
correctly reports **`INCONCLUSIVE`**. Its partial-cohort numbers cannot establish
full-capture accuracy, mission success or person scoring.

A complete full-mission recording, full-duration storage behavior and final
acceptance remain unverified. Building, self-tests, recording-only success
and the posthoc analyzer do not replace those checks.
