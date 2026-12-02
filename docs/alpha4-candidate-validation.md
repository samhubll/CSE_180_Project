# Alpha4 candidate: failed trial, 2 December 2026

Source `06284cad86348ff62c78e28615c2f5504ac0d9989ca44d680953108ff2ce9571` **failed at 8/16 views**, with `achieved_pose_gate_failed`, after **205.753757 wall seconds / 192.315 sim seconds**. It stopped and all three cleanup checks were true. Home remained unverified. This candidate is **not validated**. The predeclared protocol required two successful two-stop, sixteen-view/home repetitions; trial 2 was **not run** after trial 1 failed.

The single runtime AMCL change was `alpha4: 0.2 → 0.001`, applied while stopped. Before/after parameter dumps verified that only alpha4 changed; alpha1/2/3/5 remained 0.2 and the likelihood-field range remained 8 m. The ordinary course world and existing particle filter were retained, without truth initialization. Four ordinary no-motion AMCL requests preceded the run. Source-time perception, strict 0.05 m tight-position and 10° heading gates, home gates and bounded action attempts stayed unchanged. The frozen candidate YAML still had `min_rotational_vel: 0.4`. This retained-state trial does not isolate alpha4's causal effect.

All thirteen worker actions reported success, but the controller independently rejected the tight stop:

| Attempt | Logged position arrival XY / yaw | Logged post-Spin XY / yaw | Result |
| --- | --- | --- | --- |
| 1 | 0.003684 m / 2.504350 rad | 0.086616 m / 0.005386 rad | XY outside 0.05 m; corrective Navigate |
| 2 | 0.018849 m / 0.332753 rad | 0.038221 m / 0.189174 rad | Yaw outside 0.174533 rad; budget exhausted |

No view at the tight second stop received credit. All eight ordinary first-stop views met the existing stationary, settling, dwell, distinct-source and pose checks. Their 29 credited image sources and all 380 distinct mission-processed sources joined exact same-stamp/frame saved RGB files, with no missing images. The camera recorder automatically ended on the matching **failed** terminal result and its tail: 421 empty arrays/PPMs, zero drops, exit 0, `recording_only_pass=true`. All 421 PPM hashes were verified. Native recorder and raw-bag recorder also finalized with exit 0. These recording results do not turn the mission into a pass.

Offline source-time replay reproduced **all 40 local and 40 nested full-range scan observations**, zero mismatches at 1e−12 tolerance. Local support was 79–128, median at most 0.030 m and P90 at most 0.240 m; all local observations were healthy. Full-range P90 reached 0.506985 m at one source. The unchanged local 8 m readiness domain retained its median 0.2 m / P90 0.5 m / support 40 limits; full 20 m readings remained diagnostic. Healthy local residuals did not establish accurate global pose.

The 180 wall-second source-safety v2 cohort accepted 327 empty-array sources after 14 warmup exclusions: 189 motion and 138 stationary. It recorded no rejections, exact RGB/depth headers, timestamp-matched depth and 327 image-time TF successes. Source rate was 2.000012 Hz; latency median/P95/max was 0.273/0.309/0.363 sim seconds. Its collector contract passed, while `b3_acceptance_gate_pass_claimed=false` and no positive-box witness occurred. Odom classified 131 sources as translation, 58 as turns and 138 stationary; independently sampled native poses gave 132/58/137, differing at one stop boundary. The accepted cohort ended at **1839.900 sim seconds**, before tight arrival at 1848.120 and the later failures.

All 327 accepted source poses paired with the native Gazebo root: map/native XY discrepancy median/P95/max was **0.092161/0.341601/0.390650 m**, yaw maximum 0.054759 rad and physical tilt maximum 0.333246°. The first five stationary sources already had 0.090292 m XY discrepancy. These values neither demonstrate improved accuracy nor bound errors after the cohort ended. All saved arrays were empty; this run provides no person-localization accuracy, recognition reliability or false-negative measurement.

Every one of 428 recorded AMCL source poses paired with native and odom samples, without skips. Across 183 consecutive odom-pure rotation update windows (translation ≤1 µm, yaw change ≥0.05 rad), physical translation residual P95 was 0.165 mm. Across 125 moving/turning update windows (translation >1 µm and yaw change ≥0.05 rad), translation-vector residual P95/max was 0.423/0.478 mm and yaw residual P95/max 0.003731/0.003913 rad. Nine whole Spins were odom-pure: maximum native net XY 0.230 mm versus maximum map-estimated net XY 61.325 mm. A separate commanded Spin retained 17.160 mm native / 16.855 mm odom travel; it was not classified as pure rotation. These correlated observations are not independent calibration trials or a fitted motion-noise model.

Some map movement was useful correction, despite negligible physical translation:

| Position-alignment event → failed gate (sim s) | Native net XY | Map-estimated net XY | Map/native XY discrepancy before → after |
| --- | --- | --- | --- |
| 1848.120 → 1857.729 | 0.200 mm | 85.659 mm | 0.326346 → 0.250183 m |
| 1870.170 → 1876.173 | 0.487 mm | 49.689 mm | 0.325903 → 0.276939 m |

These reconstructions use literal event timestamps, recorded map←odom and odom←base transforms, bounded native/odom interpolation and no extrapolation. The logger does not retain the controller's exact pose-source stamp, so these are event-time diagnostics rather than identical reconstructions of every control sample. Suppressing map corrections would not demonstrate accuracy.

An independent final-Spin tail audit also found physical coasting. At the mission's Spin-result event (1875.126 sim s), odom angular velocity was still −0.2778 rad/s; the native robot then rotated another **−0.071861 rad** before odom stopped at 1875.687. From the last −0.4 rad/s command receipt to stopping, native rotation was −0.157271 rad. At the failed gate, native yaw was −0.182421 rad and reconstructed map yaw −0.189174 rad. Commands were unstamped receipt-time observations, and the bag lacks raw `cmd_vel_nav` and action-server terminal status; the precise server termination source time is unproven. This supports a separate stopping-profile investigation, not an alpha4 cause claim or an already-tested remedy.

The read-only odometry source audit found matching wheel-center track/DiffDrive separation (0.233 m) and matching physical/encoder wheel radius (0.03575 m). Fixed caster/wheel geometry predicts approximately −0.251986° body pitch, consistent with recorded poses, and cannot explain the approximately 1.060 whole-Spin odom/native yaw ratio by tilt projection. No simple geometry typo or existing independent ROS odometry-scale parameter was found. The exact installed primary implementations are [Gazebo DiffDrive 8.11.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.11.0/src/systems/diff_drive/DiffDrive.cc) and [DiffDriveOdometry 7.6.0](https://github.com/gazebosim/gz-math/blob/gz-math7_7.6.0/src/DiffDriveOdometry.cc). No geometry or odometry correction was applied.

Raw evidence is under `/tmp/cse180-validation/20261202-alpha4-candidate-01`. The offline commands were:

```bash
ruby /tmp/cse180-alpha4-trial01-offline/scan-driver.rb
ruby /tmp/cse180-alpha4-trial01-offline/motion-driver.rb
ruby /tmp/cse180-alpha4-trial01-offline/refine.rb
ruby /tmp/cse180-alpha4-trial01-offline/audit.rb
ruby /tmp/cse180-final-spin-analysis-20261202/decode.rb
ruby /tmp/cse180-final-spin-analysis-20261202/analyze.rb
```

[The evidence JSON](data/alpha4-candidate-validation.json) retains the protocol, failed events, view/image joins, actual collector flags, full motion-window summaries, candidate snapshot, and immutable input/tool/output hashes. A fixed detector-log prefix through the last camera source is hashed instead of the persistent growing log. Native truth was used only for offline validation. The next profile experiment needs a new predeclared protocol and actual completed repetitions; this failure remains separate. Full-route, positive-person, report, archive/extraction and final acceptance checks remain outstanding.
