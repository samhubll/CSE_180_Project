# Calibrated-drive repeated short-mission validation

Both declared 713 short trials completed their two stops, all 16 views and return
home, with stopped cleanup and all seven temporary Nav2 parameters restored.
Independent native scoring passed the predeclared credited-image limits of
0.25 m XY and 0.10 rad yaw. **These are short-mission qualification results,
not full-warehouse, person-detection, coverage or final acceptance results.**

Source identity:
`7132444e9f3256c3976f0610ae8d735dba16d157ffecf75ad1bda66f0b705f9d`.
The prescribed build and 216 search checks passed; detector checks reported
3 tests, zero failures and one existing skip. The separately recorded
[drive calibration](drive-calibration-live-validation.md) preceded a fresh
headless course world at normal physics for these two sequential trials.
The trials share that world's filter history; they are not independent-world
reliability trials or an isolated causal comparison.

The calibrated DiffDrive effective track is 0.246474077 m. This changes both
the command-to-wheel model and integrated odometry; physical wheel centers,
radius, collision geometry and sensors are unchanged. AMCL remains at 12 m,
alpha3 0.02 / alpha4 0.001. Search retains its source-time TF/depth policy,
8 m scan-quality domain, view/home gates and retries. StableGoalChecker still
requires its original 0.01 m/s / 0.02 rad/s stopped thresholds and 1 sim-second
dwell. No speed-threshold alignment was applied.

| Observed result | Trial 1 | Trial 2 |
| --- | ---: | ---: |
| Completed views / required | 16 / 16 | 16 / 16 |
| Wall / simulated duration, s | 484.555 / 445.719 | 453.207 / 421.284 |
| Logged map return XY / yaw, m / rad | 0.048549 / 0.059683 | 0.079955 / 0.080493 |
| Distinct credited image sources | 57 | 56 |
| Maximum credited map/native XY error, m | 0.186283 | 0.176182 |
| Maximum credited map/native yaw error, rad | 0.014738 | 0.006673 |
| Native physical return from actual initial pose, m / rad | 0.082516 / 0.042007 | 0.125415 / 0.069916 |
| Terminal map/native XY error, m | 0.183079 | 0.122042 |
| All paired AMCL means: count / maximum XY error, m | 912 / 0.361347 | 876 / 0.198908 |
| AMCL after last credit through terminal: maximum XY error, m | 0.260630 | 0.137203 |

The larger transit errors in trial 1 remain part of the evidence. The credited
source guard does not establish a 0.25 m bound throughout all movement. The
recorded map home already differed from native position by 0.174663 m and
0.182008 m respectively. Trial 2 begins at the prior actual return, only about
0.0825 m from trial 1's physical start; it does not meet the separate >=1 m
second-start scenario requirement.

## Real processed-image timing and recording

Both runs used CPU YOLOv8n, weights SHA-256
`f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36`,
320x240 rgb8 input, inference size 640, one CPU thread and configured maximum
2 Hz. Detector confidence and Search minimum confidence both remained 0.5.
The following counts use distinct nonzero source stamps inside each exact
mission interval. Source-span rate is `(n-1)/(last_source-first_source)`.
Arrival age includes inference, transport and callback scheduling; it is not
isolated neural-network compute latency. All times below are simulated.

| Measured stream | Trial 1 | Trial 2 |
| --- | ---: | ---: |
| Detector arrays with exact saved RGB inside mission | 891 | 842 |
| Their first / last source time, s | 81.900 / 526.902 | 612.900 / 1033.401 |
| Source-span rate, Hz | 1.999991 | 1.999995 |
| Count / full mission wall duration, Hz | 1.838802 | 1.857871 |
| Array arrival age median / P95 / max, s | 0.294 / 0.324 / 0.375 | 0.282 / 0.315 / 0.612 |
| Search accepted processed-array records | 699 | 649 |
| Their first / last source time, s | 81.900 / 430.902 | 612.900 / 936.900 |
| Search source-span rate, Hz | 1.999989 | 2.000000 |
| Search arrival age median / P95 / max, s | 0.315 / 0.354 / 0.402 | 0.309 / 0.348 / 0.387 |

Search's mission processing records end after the delayed-observation drain,
before home navigation. Their source-span rate does not claim continuous
Search observation during return. The camera recorder continued through the
terminal tail: 927 and 878 actual PPMs respectively, **all empty arrays**,
14 excluded warmup callbacks per run and no post-warmup recording drops.
The independent audit checked every saved PPM's bytes/hash and source/header
equality. All 57/56 credited sources additionally joined an actual saved PPM;
each of the 32 credited views satisfied the unchanged source stamps, stationary
settling/dwell, speed, finite normalized 3D TF and actual map-pose checks.
These empty images prove recording/source handling, not person recognition,
valid positive ROI depth, person accuracy or detection reliability.

The independent source-safety v2 collector covered only the first 180 wall
seconds of each recording. It accepted 318 / 322 real empty sources, with
14 / 11 warmup exclusions, zero post-warmup rejections, complete outcome
accounting, no pending remainder and maximum accepted decision age
0.342 / 0.366 sim seconds. Its source-contract flags are true;
`all_inputs_available` is false because warmup sources remain counted.
Full B3 acceptance, positive-box-header witness and production-no-fake-points
verification flags remain **false**. This collector alone cannot pass B3.

## Closed-data checks and reproduction

Raw directories are
`/tmp/cse180-validation/20261202-effective-track-mission-01/trial-{01,02}`.
All six driver/mission/recorder/collector exit files were zero and the four
recording PIDs were absent before offline SQLite analysis. Each native v2
recording covers the complete mission, with maximum source gap 24 ms.
Seven independent before/after parameter comparisons match, and the restoration
monitor's mission/dump hashes match the actual files. These are recorded
cleanup observations, not an inference from successful action results.

The exact production C++ scan-metric replay matched all 182 / 172 logged metric
containers at 90 / 86 distinct sources, with zero mismatches or local-domain
rejections in that logged sample. The replay does not certify every scan.
Native poses are validation only. Pose comparison uses finite native and odom
source brackets <=50 ms; recorded map/odom TF is interpolated at source time
without latest fallback or extrapolation. AMCL future-dates that TF edge, so
its retained brackets have a separate policy. Terminal/event snapshots are
requested exact source times, not claims to reconstruct the internal latest
control sample. No startup-probe recording was made for this qualification
world; the earlier failed 4454 startup capture is not reused here.

The JSON sidecar pins 84 raw, code, build and offline-analysis artifacts and
retains source spans, complete seven-parameter comparisons, per-view joins,
native snapshots, latency quantiles and the explicit limitations. Actual
analysis commands, after verifying recorder exits and dead PIDs, were:

```bash
bash /tmp/cse180-effective-track-mission-01-trial-01-offline/run-audit-after-closed.sh
bash /tmp/cse180-effective-track-mission-01-trial-02-offline/run-audit-after-closed.sh
python3 /tmp/cse180-effective-track-short-audit-20261202.py
```

Each analysis exited zero. Data:
[drive-calibration-short-mission-validation-20261202.json](data/drive-calibration-short-mission-validation-20261202.json).
The 74-stop/592-view missions, positive fault cases, remaining coverage decisions,
scored person scenarios, report and final package still require their own
actual evidence.
