# Actual all-ray trials: both failed before the first view

On 2026-12-02, two separately declared, fresh-world two-stop smoke experiments
used source `63c5a679dcef98aef4a7da2707b3782937031fc6c1fd53eb9c42bdf57fda762e`.
Both first trials failed `localization_recovery_wall_timeout` with **0/16 views**.
Their predeclared second repetitions were **not run**. Neither demonstrates
return home, a full mission, person accuracy, or an acceptable localization profile.

The change evaluated every real index of the actual 360-ray LaserScan, rather
than discarding alternate rays. The local 8 m domain, median ≤0.20 m,
P90 ≤0.50 m, minimum known-map support 40, image-time TF, view/home gates,
stopping, dwell, retry and deadline limits were unchanged. AMCL alpha3/alpha4
were both 0.001; alpha1/alpha2/alpha5 remained 0.2. This follows the failed
[translation-noise trial](translation-noise-live-validation.md), rather than
retagging its prospective all-ray replay as a successful live trial.

| Actual first trial | Desired physics rate | Mission wall / sim seconds | Final result | Raw / native / camera / source exit |
| --- | --- | --- | --- | --- |
| `20261202-full-rays-01/trial-01` | 1.25 | 80.004827 / 69.990 | Failed 0/16 | 0 / 0 / 1 / 1 |
| `20261202-full-rays-normal-rate-01/trial-01` | 1.0 | 79.451526 / 64.806 | Failed 0/16 | 0 / 0 / 0 / 1 |

All raw roots above are under `/tmp/cse180-validation/`. The 1.25 experiment
also changed the desired physics rate and therefore is a combined experiment.
Readbacks retained gravity `(0,0,-9.8)` and 0.003 s step size, then verified
restoration to desired rate 1.0 before stopping its owned world. The normal-rate
control used a fresh world and unchanged source/build. Desired rate is not an
achieved-rate measurement; the read-only component's reported actual rate was
zero at query and is not used as motion performance evidence.

The actual source63c5 build and 166 passing search checks belong to
`/tmp/cse180-validation/20261202-full-rays-01`. The normal-rate context's protocol
explicitly references that build; it has no newly invented build result.

## Exact bad-source diagnostics

Both failed while traveling toward the first waypoint. Each entered the existing
stopped recovery, made ten legitimate no-motion update requests, obtained zero
strictly healthy sources, and exhausted its approximately 30 wall-second recovery
deadline. Support was sufficient: the trigger was the median residual.

| Source / context | Map-to-native base XY / yaw error | Actual map-frame local support / median / P90 | Native-physical endpoint support / median / P90 |
| --- | --- | --- | --- |
| 140.502 s / desired1.25 | 0.190143 m / 0.003609 rad | 107 / 0.210 m / 0.210 m | 114 / 0.060 m / 0.090 m |
| 118.002 s / desired1.0 | 0.174527 m / 0.007304 rad | 107 / 0.210 m / 0.240 m | 112 / 0.060 m / 0.090 m |

These are exact recorded scan stamps paired with recorded source-time TF and
bracketing native poses, rather than nearest arbitrary image stamps. Native data
is an offline diagnostic only. At the faster trigger, a separate counterfactual
old180-ray replay gives support54/median0.183640/P900.210; actual360 gives
support107/median0.210/P900.210. The denser real measurements expose an
above-limit median masked by alternate-ray sampling at that source. No rays
were duplicated and no threshold was lowered.

Every recorded quality container reproduced exactly: faster **28 local +15 full
containers at24 distinct scan stamps**; normal **27 local +14 full at23 stamps**.
There were zero mismatches. Minimum local supports were91 in both trials.
The replay found8 healthy/16 rejected faster sources and8 healthy/15 rejected
normal sources. The full20 m diagnostics were retained, and never substituted
for local readiness. Last local medians remained0.210 m and0.240 m respectively.
The normal-rate result shows recurrence without desired1.25, but fresh
initialization and trajectories differ; it is not an isolated causal test of
physics rate or either AMCL alpha.

## Recording, source safety and cleanup

Native protocol2 recording passed and covered each mission. No views were
credited, so the predeclared credited-source native guard of ≤0.25 m XY and
≤0.10 rad yaw remains **UNVERIFIED**, rather than passing on an empty cohort.
The longer source collectors outlived the mission/native tails: only166/332
accepted faster sources and145/296 normal sources have native and centered
velocity brackets;166 and151 late sources remain explicitly unpaired. Among
paired sources, maximum base XY/yaw errors were0.269046 m/0.031235 rad and
0.237982 m/0.035197 rad. These are base-pose diagnostics, not person accuracy.
There were70 and66 motion-phase source records respectively; neither run reached
a commanded mission Spin, so no new pure-Spin outcome is inferred.

The faster camera saved184 hash-verified empty PPMs but remained **partial**:
one `missing_exact_rgb_history` source94.902 s preceded recorded home/start
102.141 s. All76 actual mission-processed sources join a saved PPM. The normal
camera completed with165 empty PPMs, no drops, and all72 processed sources joined.
Those exact joins do not override the faster camera's nonzero exit.

Faster sourceV2 completed with332 accepted,15 warmup-excluded, and two
`depth_match_missing` rejections at100.902 s and175.602 s. The first preceded
home/start; the second followed mission end172.131 s. Normal sourceV2 completed
with296 accepted,14 warmup-excluded and no rejections. Both retain overall
**NONPASS/A4false**: their final AMCL sample became stale during the longer
stationary cohort after Search's mission/refresh loop ended. The narrower motion
source contract was true, with observed source-span rates1.987988 and2.000027 Hz
and maximum source-arrival ages0.483 and0.408 sim seconds. These flags do not
prove a full B3 acceptance gate or excuse an unsuccessful mission.

Both actual missions reported stopped, cancellation responses received, worker
reaped and parameter restoration acknowledged. Independent post-terminal dumps
verified **all seven** values against the original snapshot: XY0.25, yaw0.25,
statefultrue, progress radius0.5, GoalAngle0.5, PathAngle0.5, and GoalAngle enabled.
Home navigation and return errors remain unverified.

## Reproduction and evidence

[Compact evidence JSON](data/full-rays-live-validation.json) records the original
protocols, actual exits and collector flags, trigger/native records, exact replay
summaries, all seven restoration comparisons, physics readbacks and immutable
input/helper/artifact SHA256 values. Detector evidence uses the fixed prefix
through the camera tail rather than hashing a growing persistent log.

Only finalized recordings were opened. Offline preparation was:

```bash
ruby /tmp/cse180-prepare-full-rays-analysis.rb trial-01 20261202-full-rays-01
ruby /tmp/cse180-prepare-full-rays-analysis.rb trial-01 20261202-full-rays-normal-rate-01
```

Each generated `/tmp/cse180-<context>-trial-01-offline` directory ran
`scan-driver.rb`, `motion-driver.rb`, `refine.rb`, and `audit.rb`; all eight stage
exits were0. Replay uses
[pair-scan-motion-all-rays.rb](validation-tools/pair-scan-motion-all-rays.rb)
SHA256 `577813e20b96a787c94d104ce8414200451584cbb272f75811bb753b00db6f11`.
The original180-ray helper is preserved. Native interpolation requires actual
brackets; no extrapolation fills the long collector tails. Replay speed was not
benchmarked. Native truth was never published to ROS or used for runtime goals,
localization or detections. No new production changes or acceptance gate results
were made by this analysis.
