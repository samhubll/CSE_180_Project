# Position-phase heading policy: failed trial, 2 December 2026

Source `620408873ca9020b97c85ee42b8d2a6168a1b6288c2d6632717a81c0f7a7358c` **failed at 8/16 views** with `achieved_pose_gate_failed`, after **405.205404 wall seconds / 329.025 sim seconds**. Search reported stopped and all three cleanup checks true. Home remained unverified. The predeclared two-repetition protocol halted after this failure: **trial 2 was not run**. This profile is not validated for the required mission.

The change added a seventh typed Nav2 parameter to the existing snapshot/restore: `FollowPath.GoalAngleCritic.enabled`. Position Navigate policies requested `false`, while their yaw allowance remained 3.2 rad; the separate MRTP Spin still attempted the original viewing heading. Preflight verified the original enabled value was true. The same loaded `StableGoalChecker` library, SHA256 `43e5231299b183c3d667d86d54808f98e7e72eeb427420cec3d16c39a880a971`, required 1 sim second of continuous current-pose/stopped conditions, with a 0.25 s sample-gap limit. Inner tight XY stayed 0.02 m, stopped thresholds 0.01 m/s and 0.02 rad/s. All outer 0.05 m / 10° view gates, home limits, two-attempt budgets, deadlines and source-time perception remained unchanged.

The run used a fresh ordinary course launch and legitimate configured initial pose, without truth seeding. AMCL alpha4 stayed 0.2, laser range 8 m and minimum Spin velocity 0.1 rad/s. Planned repetitions would have been consecutive runs in the same world/filter, with a newly recorded actual home each time. Actual plugin process/maps/XML/resource and parameter records are retained; metadata argv correctly uses NUL splitting in this runner.

All thirteen worker actions returned success. Both tight position actions reached their inner position goal, but the strict controller rejected the following XY checks:

| Attempt | Logged position arrival XY / yaw | Logged post-Spin XY / yaw | Consequence |
| --- | --- | --- | --- |
| 1 | 0.015615 m / 2.000169 rad | 0.115436 m / 0.089938 rad | XY outside 0.05 m; corrective Navigate |
| 2 | 0.014980 m / 2.547512 rad | 0.198514 m / 0.074233 rad | XY outside 0.05 m; shared budget exhausted |

Both post-Spin headings were inside 10°. Neither tight-stop attempt received view credit or home success. Tight position actions took 144.110970 and 55.358015 wall seconds; their following Spins took 9.297740 and 9.795481. These successful position-phase outcomes do not isolate a causal improvement over the differently initialized, interrupted previous trial, and do not establish full tight-pose behavior.

Closed-recording event-time reconstruction distinguishes actual body motion from map-estimate changes:

| Alignment → failed gate (sim s) | Native net XY | Map-estimated net XY | Map/native XY discrepancy before → after |
| --- | --- | --- | --- |
| 350.181 → 358.656 | 0.512 mm | 0.123782 m | 0.077602 → 0.078465 m |
| 403.881 → 413.085 | 0.366 mm | 0.186779 m | 0.103919 → 0.103252 m |

For example, the first interval's native Y stayed near −15.60195 m while map Y changed from −15.663107 to −15.539329 m. In the second, native Y stayed near −15.54684 while map Y changed from −15.641620 to −15.454887. Native target distances were approximately 0.08093→0.08133 m and 0.11889→0.11898 m. Here the map error changed direction while its absolute magnitude stayed comparable. This identifies an estimate change during almost stationary turns; it does not identify its cause or justify a motion-noise tuning. Earlier useful-correction examples remain separate.

The reconstruction uses actual recorded map←odom, odom←base and native samples, bounded native/odom interpolation within 50 ms and no extrapolation. The logger omits the controller's exact pose-source stamp, so literal event-time reconstructions need not equal every slightly older logged control sample.

The raw bag, native v2, camera v4 and source-safety v2 collectors all finalized with **exit 0**; mission and driver exited 1. Native metadata reports protocol 2, 24,030 samples, recording pass, completed collection and covered mission interval. This is integrity evidence for a **failed** mission. It does not exercise an actual cancelled-v2 recording case. This analysis opened SQLite only after the driver and recorders finished.

All **67 local and 67 nested full-range scan observations** reproduced exactly, at 67 distinct source stamps, zero mismatches at 1e−12 tolerance. Local support was 46–133; maximum median/P90 was 0.060/0.270 m, and all local observations were healthy. One full-range observation exceeded its diagnostic P90 limit; maximum full P90 was 0.510 m. The unchanged local 8 m readiness domain retained median 0.2 m / P90 0.5 m / support 40; full 20 m remained diagnostic. Maximum map/native XY discrepancy at the logged scan samples was 0.269687 m. Healthy residuals do not certify tight global positioning or person accuracy.

The completed 180 wall-second source-safety cohort accepted **280 empty-array sources**, after 13 warmup exclusions, with no rejections: 179 motion and 101 stationary. Odom and centered native classification agreed on 108 translation, 71 turning and 101 stationary samples. It verified exact headers, timestamp-matched depth and image-time TF; source rate was 2.000000 Hz and latency median/P95/max 0.306/0.366/0.414 sim seconds. Its pass is collector-only; B3 production acceptance and a positive-box header witness remain unclaimed.

All 280 accepted sources paired with native poses. Map/native XY discrepancy median/P95/max was **0.146571/0.258163/0.282912 m**, yaw maximum 0.059315 rad, and sampled physical tilt maximum 0.251996°. The cohort spans **76.401–215.901 sim seconds**, before tight arrival at 350.181. It is not a whole-mission or person-accuracy bound.

All eight ordinary first-stop views met the unchanged source-time pose, stopped, settling, dwell and distinct-image checks. Their 29 credited sources joined saved RGB files; maximum credited heading error was 0.108627 rad, and maximum native/map XY discrepancy at those sources was 0.198520 m. No tight-stop view was credited. The camera automatically ended on the matching failed result: **696 exact RGB PPMs, all empty detection arrays, zero drops**, recording-only pass true. Every PPM hash and all 653 distinct mission-processed source joins were verified, with none missing. No future RGB was deferred in this run, so it supplies no live deferred-release witness. Empty detections do not establish recognition reliability, false negatives, confirmation or person-localization accuracy.

All 733 AMCL source poses paired without skips. Across 354 moving/turning update windows, translation-vector residual P95/max was 0.420/0.546 mm and yaw residual P95/max 0.003787/0.004188 rad. Ten odom-pure whole Spins had native net XY at most 0.635 mm versus map-estimated net XY up to 0.136905 m. These correlated measurements are not independent stochastic calibration trials.

The actual post-terminal dump verified **all seven parameters restored exactly**: XY/yaw tolerances 0.25/0.25, stateful true, movement radius 0.5, GoalAngle/PathAngle thresholds 0.5/0.5 and GoalAngle enabled true. Original snapshots, policy events, acknowledgement and independent dump comparison are preserved.

Raw evidence is under `/tmp/cse180-validation/20261202-position-heading-policy-01`. The offline commands were:

```bash
ruby /tmp/cse180-prepare-position-heading-policy-analysis.rb trial-01
bash /tmp/cse180-position-heading-policy-trial-01-offline/run.sh
```

[The evidence JSON](data/position-heading-policy-validation.json) retains actual outcomes, action/gate events, native and source records, credited image joins, replay/motion summaries, seven-parameter restoration, deployed artifacts and immutable hashes. A fixed detector-log prefix is hashed instead of the growing original. This analysis used no ROS/Gazebo calls, builds, Git operations, production changes or truth input to runtime. Next work must address measured post-turn estimate changes while preserving strict gates and actual accuracy checks. Required passing repetitions, full route, positive-person validation, report, archive/extraction and final acceptance remain outstanding.
