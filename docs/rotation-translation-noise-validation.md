# Fresh alpha4-only trial: views complete, mission and native guard fail

The actual first trial at
`/tmp/cse180-validation/20261202-rotation-translation-noise-01/trial-01`
**failed `achieved_pose_gate_failed` after16/16 views** on2026-12-02.
It ran614.360198 wall seconds /492.891 sim seconds. Home completion remains
unverified; the predeclared second repetition was **not run**. Independent
credited-source native validation also **failed**. This profile is not adopted.

Source was
`5e03ea676027f67002297c8239e2cab52196f4bfde96e3c0992305ca7b4739d0`;
the actual build and166 search checks passed. A fresh ordinary course world used
the configured initial pose, normal desired physics rate1.0, AMCL alpha3 restored
to course0.2 and alpha4=0.001. Alpha1/2/5 remained0.2. The existing braking,
position-then-Spin policy and seven-parameter snapshot/restore were retained.
All360 actual scan rays, local8 m/.20median/.50P90/40support, inner position gate,
stopped dwell, outer view/home tolerances, retries and deadlines were unchanged.
No native truth initialized or drove runtime localization. This differs from the
earlier retained-filter alpha4-only failure and two-field experiments; it does
not establish isolated causality across those different worlds.

## Actual failure and independent accuracy

All16 credited views passed their recorded map-frame source-time pose, stopped,
settle/dwell and distinct-image requirements. The54 credited images all join
hash-verified PPMs. Maximum credited tight-waypoint XY error was0.040484 m and
maximum heading error0.129619 rad, inside the unchanged map-frame view limits.
However, maximum credited map-to-native base XY error was **0.292021 m**,
above the predeclared0.25 m native adoption limit. Maximum yaw error0.017581 rad
was inside0.10. The worst source390.900 s, waypoint2/heading1, had map position
`(3.860314,-15.657575)` versus native`(3.758699,-15.931346)`.
Passing the recorded view gates does not imply accurate global localization.

The first home Navigate paused for localization recovery. After recovery, the
second Navigate and expected final Spin both returned success. At the final
gate576.627 s, recorded map-to-home XY error0.081060 m was inside0.25, while
**yaw error0.118154 rad exceeded0.10**. The mission correctly failed; a
successful action is not home acceptance.

Literal event-time reconstruction gives additional adverse evidence:

| Event | Native base XY | Map-to-native base XY error |
| --- | --- | --- |
| Begin final heading alignment566.742 s | `(2.010640,-21.993152)` | 0.715600 m |
| Failed home gate576.627 s | `(2.010467,-21.993419)` | 0.728048 m |

The final interval physically translated0.318 mm while the reconstructed map
position shifted13.404 mm. Native yaw changed from−1.696864 to+1.704024 rad:
wrapped rotation−2.882297 rad versus requestedSpin−3.017468 rad. Final native
yaw was0.134024 rad from desired1.57. This is real heading residual as well as
substantial XY estimate error. These samples use literal event timestamps;
the exact controller pose source stamp and action-server termination time were
not logged, so this is not a braking/coast attribution.

## Scan, source and motion evidence

Closed-bag replay reproduced **110 local +101 full diagnostic containers at104
distinct scan stamps**, with zero mismatches and minimum local support70.
Of those104 sources,103 passed local readiness and one failed:524.502 s had
support86/median0.090 m/P900.540 m. Its map-to-native XY error was0.635037 m;
native-physical endpoints gave support79/median0.060/P900.090.
Existing bounded recovery made four legitimate no-motion requests, obtained
three fresh strict healthy sources, and resumed home navigation. No numeric
quality threshold was relaxed. Eleven full20 m diagnostic rejections were
healthy in the local8 m domain; they are not eleven runtime recoveries.
Maximum base XY error over logged scan stamps reached0.732194 m. Low local
scan residual or small covariance therefore does not establish global accuracy.

SourceV2 completed **275 accepted images,12 warmup exclusions,0 rejections**;
overall pass/A4 and its narrower motion contract were true. Source-span rate
was1.999985 Hz; arrival-age median0.318/P950.402/max0.537 sim seconds.
Its180 motion/95 stationary sources include117 odometry translation intervals,
63 in-place turns and95 stationary records. All275 sources pair with native
poses, maximum XY0.135132 m/yaw0.053349 rad. **This source cohort ends211.902 s**,
before the tight views and return, so it does not represent the later errors.

Across483 actual AMCL update intervals with odometry translation>1 µm and
absolute yaw change≥0.05 rad, body-frame odometry/native translation residual
P95 was0.435489 mm, maximum0.551591 mm; yaw residualP95 was0.003639 rad,
maximum0.004528 rad. Sixteen odometry-pure commanded Spins physically
translated at most0.848325 mm, while map displacement reached0.097330 m.
Their odometry/native yaw increment ratio ranged1.05256–1.06205, median1.05858.
These measurements do not justify changing robot geometry or overriding
odometry. Earlier runs retain examples of useful AMCL corrections, so map
movement during a physically stationary Spin is not automatically harmful.

## Recording, restoration and reproduction

Raw/nativeV2/cameraV4/sourceV2 all exited0. Native recording passed with35015
samples and mission interval coverage. Camera recording completed with1026
empty PPMs/no drops, with **all54 credited and721 mission-processed image
sources joined**. There were no nonempty camera arrays and no person-accuracy
claim. Source contract success is separate from this failed mission/native guard.

Stopped, cancellation responses, worker reaping and restoration were recorded.
An independent actual post-terminal parameter dump matched all seven original
values: XY0.25, yaw0.25, statefultrue, progress radius0.5, GoalAngle0.5,
PathAngle0.5, GoalAngle enabledtrue. Home navigation is not relabeled completed.

[Compact evidence JSON](data/rotation-translation-noise-validation.json) retains
the original protocol, actual outcomes, source scope, all54 credited native
records, recovery, final event-time pairs, exact replay summaries, runtime
plugin provenance, restoration comparisons and immutable raw/helper hashes.
The detector trace is a fixed prefix through the camera tail, not a growing-log
hash. Earlier adverse
[alpha4](alpha4-candidate-validation.md),
[two-field noise](translation-noise-live-validation.md) and
[all-ray/rate](full-rays-live-validation.md) outcomes remain failed.

Only finalized SQLite was read. Commands were:

```bash
ruby /tmp/cse180-prepare-rotation-translation-analysis.rb trial-01
bash /tmp/cse180-rotation-translation-noise-01-trial-01-offline/run.sh
ruby /tmp/cse180-rotation-translation-noise-01-trial-01-offline/quick-credited.rb
```

All four generated scan/motion/refine/audit stage exits were0. Pairing uses the
frozen real-ray helper with source-time recorded transforms and actual native
brackets; there is no extrapolation. Analysis neither changed production nor
published ROS/native data. A full mission, person accuracy and complete coverage
remain unverified.
