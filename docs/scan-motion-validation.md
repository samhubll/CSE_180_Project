# Motion-bearing scan failure: exact-time offline diagnosis

The `20261201-goal-angle-01` two-stop trial **failed 0/16 views** after
**12.209239 wall /3.465 simulated seconds**. Its reason was
`scan_map_localization_consistency`; it did not reach the tight waypoint or
return home. This failure does not isolate the goal-angle policy as its cause.
The source identity is `ff229842901babc627e79cda4578ffb0b0c73c5e4efd60f3491cb5e9eb6168ca`.

The [compact evidence](data/scan-motion-pitch-failure-20261202.json) pins the
actual mission, native Gazebo poses, bag, recorded map, calculation sources
and outputs. The following are paired **source timestamps**, not arrival
poses or latest-TF substitutions.

| Scan source | Native body pitch | Map/world base xy error | Production median/P90 | Known hits |
| --- | ---: | ---: | ---: | ---: |
| 34.602 s, stationary | −0.251871° | 0.0000196 m | 0.060 /0.090 m | 61 |
| 36.900 s, moving | −4.823525° | 0.0000878 m | 1.290 /2.994 m | 121 |
| **37.002 s, failed sample** | **−5.132807°** | **0.0004760 m** | **1.212426 /2.979777 m** | **119** |
| 37.500 s, after stopping | −0.217688° | 0.0057899 m | 0.060 /0.090 m | 68 |

At 37.002 s, reconstructed map/base is
`(2.11552845,-21.16008639,yaw=1.63522094)` and independent native base is
`(2.11540846,-21.16054698,yaw≈1.63496265)`: yaw error **0.0002583 rad**.
Native brackets are **36.999 /37.008 s**, without extrapolation. The actual
AMCL message at the same scan source is `(2.11597840,-21.15786571)` with small
finite covariance. Recorded map/odom transforms remain near their initial
values; these samples do not contain a metre-scale frame jump.

Replaying the saved `/scan`, exact-source TF and actual recorded `/map`
through the **unchanged production DistanceField** reproduces the failed
median, P90 and support **exactly**. Substituting native planar pose still
produces **1.219706 /2.979777 m**, 118 known hits. A gross map/base pose error
therefore does not explain this particular residual failure. Ordinary AMCL
one-second future transform stamps are retained as source brackets; no
latest-time transform is substituted.

The source robot physically pitches during the initial acceleration. A rigid
composition of native body pose with the recorded lidar mount
`(-0.04,0,0.192915)`, yaw π/2, reconstructs many low-height ray endpoints.
Of the **171** stride-valid rays at the failed source, **55** lie at world
z=0.01–0.02 m, **66** at or below 0.03 m and **73** at or below 0.05 m.
The corresponding stationary scan has zero endpoints in those bands.
Finite raw ranges increase from 225/360 at rest to 345/360 at the failed
scan. This supports out-of-plane ray geometry; identifying every low return
as the floor remains an inference, not per-ray object-label evidence.

As an explicitly **post-hoc, truth-only sensitivity calculation**, removing
reconstructed endpoints at z≤0.05 m leaves 47 known hits with median/P90
**0.030 /0.090 m**. The output retains all four explored cutoffs
0.02/0.03/0.05/0.10 m, including less favorable results. This is not a
production filter, a predeclared acceptance criterion or a pass for the
original scan. Production never receives these native poses. The measured
pitch also exceeds the earlier conditional 2° physical domain during motion;
stationary/virtual-TF bounds cannot simply be extended to this moving interval.
No positive-person accuracy was measured here.

## Capture and reconstruction limits

The planned 420-wall-second source/odometry captures were deliberately
interrupted **after** the mission had failed and reported stopped cleanup.
Their incomplete/nonpassing flags are preserved. The supplementary 90-second
probe began after mission/owned-detector shutdown: zero processed images,
no qualifying motion and no B3 proof. The recorder exited **143**, rather
than zero; it logged `Recording stopped`, wrote metadata and the read-only
SQLite integrity check reports `ok`. These facts establish readable retained
bytes, not full-capture or graceful-zero-exit acceptance.

Native selection uses the exact root name `turtlebot4`. Its native base-link
relative transform is identity. Map is compared directly to world, without an
alignment fit. Position uses linear interpolation and rotation shortest-arc
SLERP, requiring native/odom brackets within 0.05 s on each side. The recorded
virtual map/odom/base chain is checked planar; the static shell/lidar chain
is checked explicitly. Rigid sensor mounting and source-time acquisition are
assumptions; rendering latency and every visual occluder are not established.
The actual scan reports `scan_time=0` and `time_increment=0`, so no invented
per-ray timestamps or deskew are used.

## Reproduce offline

These commands use Ruby, native SQLite and a standalone C++ calculation; they
start no ROS node, publish no message and command no robot. Use a **new** output
directory. Raw capture files remain under ignored validation storage.

```bash
scan_run=/tmp/cse180-validation/20261201-goal-angle-01
scan_replay=/tmp/new-scan-motion-replay
ruby docs/validation-tools/decode-scan-motion.rb "$scan_run" "$scan_replay" \
  34000000000 39000000000 > /tmp/new-scan-motion-decode.log
ruby docs/validation-tools/pair-scan-motion.rb "$scan_replay" \
  > /tmp/new-scan-motion-pairs.log
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/validation-tools/scan-motion-quality.cpp search/src/localization_quality.cpp \
  -o /tmp/scan-motion-quality
/tmp/scan-motion-quality "$scan_replay/bag-grid.json" \
  "$scan_replay/paired-geometry.json" "$scan_replay/recomputed-metrics.json"
```

The executed reproduction used `/tmp/cse180-scan-motion-final-01`; it replayed
51 scans. Decoder syntax and the three observed source/production residual
cross-checks pass; these are diagnostic checks, not mission acceptance.
A subsequent separately declared fresh motion-profile trial is recorded at
`/tmp/cse180-validation/20261202-motion-01`, declared `2026-12-02T00:05:16Z`.
It changes coherent controller/smoother acceleration and speed limits while
retaining the experimental AMCL profile and every strict mission/person gate.
Its outcomes must be measured independently; this failed run does not certify
the new motion profile, localization accuracy or coverage.
