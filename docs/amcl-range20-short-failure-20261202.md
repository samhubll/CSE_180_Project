# Range-20 short trial: failed, 2026-12-02

The first range-20 qualification trial failed **0/16 views** with
`localization_recovery_wall_timeout` after **83.456989 wall seconds**
(65.295 simulated seconds). The second repetition did not start. This packet
preserves the failed mission and interrupted history capture; it establishes
neither qualification nor full-mission acceptance.

Production source identity:
`6bafff53f278b0b4c5132988ef2f34fc0e0870881da8cfef2bd13b923804ea76`.
Relative to parent `55edf217…`, the only production change was AMCL
`laser_max_range: 12.0 → 20.0` plus its YAML comment. The C++ controller,
perception, 8 m readiness domain, thresholds, drive calibration, motion-model
alphas, startup prior and detector settings stayed unchanged. A fresh world
and particle-filter history mean this single trial is not an isolated causal
comparison of the range setting.

The actual automated build passed 217 search tests and three detector tests
with one detector skip; all six build/check command exits were zero and source
identity stayed unchanged. Its overall acceptance result remained
`INCOMPLETE`.

![Closed diagnostic measurements](assets/amcl-range20-short-failure-20261202.png)

## Closed recording and failure

Raw recorder, NativeV2 and CameraV5 exited zero. An independent diagnostic
closure guard verified all four recorder PID/start tokens absent and no
writable descriptor on the canonical SQLite database before reading it.
Mission exit was 1, driver exit 125 and repetition exit 1.
`source-safety-v2.exit` is **missing**. Its actual JSON reports interruption
by signal 15 after 173.022 of the planned 180 wall seconds, with
`collection_completed=false` and `pass=false`. These facts do not satisfy the
normal qualification guard. The driver reported a child exceeding its wall
deadline; no signal-sender trace was captured.

At 51.405941919 wall seconds the unchanged readiness check rejected scan
source **135.702 s**: median **0.209999995 m > 0.20 m**, P90 0.329999993 m
and 107 known endpoints. Reported AMCL variances were XX 0.000198888,
YY 0.024777452 and yaw 0.006470796. Recovery issued ten no-motion requests,
credited zero healthy sources and timed out after 30.047888 wall seconds.
The result reported stopped, worker reaped, cancellation responses received
and parameter cleanup complete. Independent readback confirmed all seven
controller parameters restored.

## Scan replay and independent poses

The existing C++ distance-field evaluator reproduced **all 43 logged metric
containers exactly**: 28 local and 15 full-range diagnostics from 24 distinct
scan sources. This cohort includes every logged metric container and the
final result, rather than every raw scan. Full-range diagnostics remained
excluded from readiness. Native positions below are validation only.

| Exact source | Map-TF XY error | Map-TF yaw error | Local median / P90 / support | Native physical median / P90 / support |
|---|---:|---:|---|---|
| Trigger 135.702 s | 0.198897 m | 0.022027 rad | 0.210 / 0.330 m / 107 | 0.060 / 0.090 m / 115 |
| Stopped tail 162.702 s | 0.177483 m | 0.015414 rad | 0.210 / 0.300 m / 107 | 0.060 / 0.090 m / 115 |

At the trigger, direct AMCL mean paired with Native at that same header has
signed XY error **(−0.170974, +0.069535) m**, norm **0.184573 m**, and yaw
error **−0.007366 rad**. Source-time TF differs from that mean by 0.041682 m.
AMCL's recorded one-second future-dated map/odom edge, composed with odometry
at its underlying measurement time for diagnosis only, reconstructs all 141
same-header means within 1.74e−14 m. Reprojecting the trigger scan at the
direct AMCL mean still gives median **0.210 m**, P90 0.270 m and support 106.
It therefore still fails the unchanged 0.20 m median limit.

The last actual AMCL mean, source **144.501 s**, has XY error 0.177483 m and
yaw error −0.015414 rad. Its pose bias persists in source-time TF through the
stopped tail and mission terminal source 164.862 s. Across the 141 actual
AMCL headers, direct-mean XY error has median 0.261191 m and maximum
0.316487 m. The source-time TF effect is measurable, but does not explain
away the posterior bias or residual rejection at rest. The readiness median
is not itself an absolute-XY-error test, and this trial does not calibrate
that threshold.

For independent odometry scoring, one fixed rigid alignment at the recorded
home source was applied only in the offline scorer. Across 1,814 actual
odometry-source poses, maximum XY drift was 0.0356072 m and maximum absolute
yaw drift 0.0657423 rad; maximum source gap was 36 ms. The source-time
map/odom change, compared with retaining its initial value and propagating
recorded odometry, displaced the final estimated XY by
(−0.231095, −0.090317) m and yaw by +0.045043 rad. These observations separate
incremental odometry and posterior correction effects; they do not uniquely
identify a likelihood, map or motion-model cause. No alignment or Native
coordinate was supplied to ROS, recovery, route selection or parameter fitting.

## Physical tilt and long-return hypothesis

Actual pitch was −0.251871° at home and −0.251996° at the trigger and stopped
tail; roll was approximately zero. The prior failed range-12 trial's logged
physical tilt ranged 0.251153–0.251996°, so this is not a new tilt excursion.
At the trigger, actual finite ray counts were 267 at ≤8 m, 18 at 8–12 m,
29 at 12–20 m and zero beyond 20 m. The 29 long-return physical endpoints
were **0.1203–0.1386 m above the floor**, and no finite endpoint was within
1 cm of the floor. Native planar-versus-physical endpoint XY differences
were below 0.000912 m. Both native projections gave the same local median
and P90. This event does not support the proposed floor-return/3D-tilt
explanation; other map/sensor-model mismatch remains possible.

## Camera and incomplete history

CameraV5 saved **173 distinct images**, all with empty detection arrays,
zero boxes and zero recorded drops. All 173 PPM lengths, source headers and
SHA-256 hashes were independently verified. The mission-source interval
contains 130 distinct images: 2.000 simulated Hz and 1.627539 Hz by callback
wall arrival; image-to-callback ages have median/P95/maximum
**0.306 / 0.360 / 0.525 simulated seconds**. Actual RGB subscription QoS was
reliable, volatile, KEEP_LAST 50. Empty-only data establishes no person
recognition or localization accuracy.

The interrupted history has 286 accepted sources, including 131 after
mission terminal. Its 156 exact source overlaps with saved camera frames
have matching headers, box counts and image-time lookup records. The history
is partial; these matches do not promote its failed/incomplete status to
acceptance. Search's 72 recorded processing entries are from traveling;
observation processing paused during recovery.

## Reproduction and evidence

Actual run root:
`/tmp/cse180-validation/20261202-amcl-r20-mission-01`.
Its retained `begin-owned.sh`, `start-repetitions.sh`, `protocol.json`,
`run-trial.sh` and trial logs describe the root-owned Gazebo launch and
trial. Offline analysis used only closed recordings:

```bash
ruby /tmp/cse180-amcl-r20-mission-01-trial-01-offline/closed-guards.rb
ruby /tmp/cse180-amcl-r20-mission-01-trial-01-offline/scan-driver.rb
ruby /tmp/cse180-amcl-r20-mission-01-trial-01-offline/tail-tf-decoder.rb
python3 /tmp/cse180-amcl-r20-causal-20261202/score_only.py
python3 /tmp/cse180-amcl-r20-causal-20261202/score_all_odometry.py
python3 /tmp/cse180-amcl-r20-causal-20261202/direct_amcl_trigger.py
ruby /tmp/cse180-amcl-r20-camera-history-audit-20261202/audit.rb
python3 /tmp/cse180-amcl-r20-causal-20261202/plot_scores.py
python3 /tmp/cse180-amcl-r20-causal-20261202/freeze_packet.py
```

These tools retain existing-output guards where applicable; use a fresh
output directory for a complete rerun. The public
[data packet](data/amcl-range20-short-failure-20261202.json) records the
actual closure exceptions, source stamps, selected exact replays, Native and
AMCL scores, partial camera/history audit, raw-file hashes and analysis tool
hashes. Raw data stays under `/tmp` and is not committed.

No gate was loosened and no second qualification, positive-person fixture,
full mission or coverage acceptance is claimed. The next decision must
address the measured posterior/residual behavior and the interrupted history
capture before another qualification attempt.
