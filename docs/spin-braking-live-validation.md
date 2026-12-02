# Spin braking trial: failed mission, 2 December 2026

Source `94de32ad44a2a5d610481659475901971e13a2cdb931a414497b0ac9611a3e1a` **failed at 8/16 views** with `achieved_pose_gate_failed`, after **227.000908 wall seconds / 182.814 sim seconds**. The robot stopped and all three cleanup checks were true; home remained unverified. The predeclared protocol required two sixteen-view/home runs and stopped after the first failure. **Trial 2 was not run.** Reduced measured Spin coasting does not validate this mission or profile.

This trial started a fresh ordinary course world using its configured initial pose, without Gazebo pose seeding or teleporting. Relative to the baseline profile, the single change was `min_rotational_vel: 0.4 → 0.1`; AMCL alpha4 was restored to 0.2. Runtime `behavior-before.yaml` and `amcl-before.yaml` verified these settings and simulated time. Source-time perception, local scan-health limits, tight 0.05 m position / 10° heading gates, home limits and the shared bounded attempt budget stayed unchanged. Four ordinary no-motion AMCL requests preceded the run. Earlier failed sources remain separate; this fresh-world run is not a controlled causal comparison with their different trajectories and filter states.

Twelve worker actions returned success. The strict controller still rejected both attempts at the tight second stop:

| Phase | Logged XY / yaw error | Outcome |
| --- | --- | --- |
| First position arrival | 0.005275 m / 2.241451 rad | Position accepted; expected Spin |
| After that Spin | 0.057292 m / 0.097129 rad | XY outside 0.05 m; corrective Navigate |
| After corrective Navigate | 0.082773 m / 1.151210 rad | XY outside 0.05 m; budget exhausted |

The final Navigate's yaw allowance belongs to its position phase. Since actual outer XY failed, no second expected heading-alignment Spin began. Successful worker results supplied no tight-stop view credit or home success. All eight ordinary first-stop views met the existing source-time pose, stopped, settling, dwell and distinct-image checks; their 30 credited source images joined exact saved RGB files. Maximum credited heading error was 0.040644 rad. No tight-stop view was credited.

Recorded Spin stopping motion improved relative to the retained baseline measurements:

| Recorded cohort | Spins | Absolute native rotation after mission result: median / maximum |
| --- | --- | --- |
| Baseline `3bb…`, minimum 0.4 rad/s | 13 | 0.071567 / 0.087326 rad |
| This trial, minimum 0.1 rad/s | 9 | 0.003934 / 0.008891 rad |

The baseline's last Spin rotated another 0.082653 rad after the mission received success and stopped 0.597 sim seconds later. This trial's last Spin rotated another −0.000646 rad and stopped 0.081 sim seconds later. These are event-to-stop observations from actual source-stamped native poses and odometry, not action-server termination latency or independent reliability trials. Commands were unstamped bag-receipt observations; raw `cmd_vel_nav` and action-server status were not recorded. Every exact 0.1 rad/s command in this trial was an earlier acceleration crossing, not a final minimum-speed plateau. The corrected analysis therefore excludes an inappropriate startup-to-stop “floor coasting” metric; the provisional output remains retained for audit.

The final Navigate's post-result failure was **not explained by physical coasting after Search received success**. At its result event (284.931 sim s), odometry was already stopped. Between that event and the failed gate at 285.762, native net XY changed only **0.000000168 m**, odom XY did not change, and reconstructed map XY shifted 0.008999 m. The map estimate was already approximately 0.084969 m from the target at the result event. One second earlier, it was approximately 0.021314 m away; physical travel over that second was only approximately 0.01164 m while the map estimate moved approximately 0.06743 m.

A stopped-goal-checker change is not established as a remedy by this tail alone. The first sampled source satisfying the considered 0.01 m/s / 0.02 rad/s stopped thresholds occurred at 284.760 sim s, with reconstructed XY error 0.019063 m; that check could accept before the subsequent map correction. Actual action-server completion source time and the controller's exact pose-source timestamp were not recorded. Event-time reconstructions use recorded source-time transforms with bounded native/odom interpolation and no extrapolation; they need not equal every slightly older control sample.

During the first tight heading alignment, native root net translation was approximately 0.392 mm while the map/native XY discrepancy decreased from 0.249517 to 0.197678 m. Some map movement was useful correction. Suppressing corrections or accepting action success alone would not demonstrate accurate tight positioning.

Offline replay reproduced **all 39 local and 39 nested full-range scan observations**, at **38 distinct scan source stamps**, with zero mismatches at 1e−12 tolerance. Local support was 44–132, maximum median/P90 0.090/0.180 m; all were healthy. Full-range maximum P90 was 0.360 m. The unchanged local 8 m readiness gate retained median 0.2 m / P90 0.5 m / support 40; full 20 m readings remained diagnostic. Maximum map/native XY discrepancy at these sparse scan samples was 0.240394 m. Healthy local residuals did not certify global pose accuracy.

The 180 wall-second source-safety v2 collector accepted **275 empty-array sources**, with 18 declared warmup exclusions and no rejections: 151 motion, 124 stationary. It verified image-time TF for all accepted sources, exact RGB/depth headers and timestamp-matched depth. Source rate was 2.000029 Hz; latency median/P95/max was 0.300/0.354/0.411 sim seconds. Odom and centered native measurements agreed on 107 translation, 44 turning and 124 stationary samples. The collector pass remains scoped to its source contract: `b3_acceptance_gate_pass_claimed=false`, no positive-box witness and no production no-fake-points proof.

All 275 accepted sources paired with the full native recording. Their map/native XY discrepancy median/P95/max was **0.057873/0.159954/0.232678 m**, yaw maximum 0.046350 rad, and physical tilt maximum 0.317756°. This cohort ended at **233.400 sim seconds**, before tight arrival at 257.325; it does not bound the later failures. The initial cropped decoder omitted 15 pre-mission source brackets; the retained full-native refinement pairs all 275 rather than silently treating the earlier 260-source subset as complete.

All 404 recorded AMCL source poses paired without skips. Across 92 moving/turning update windows, translation-vector residual P95/max was 0.433/0.572 mm and yaw residual P95/max 0.003835/0.004848 rad. Eight whole Spins were odom-pure: native net XY maximum 0.635 mm versus map-estimated maximum 88.863 mm. A separate commanded Spin included 27.287 mm native / 27.041 mm odom travel and was excluded from pure-rotation statistics. These correlated windows do not fit a stochastic motion-noise model.

Raw-bag, native-pose, camera and source-safety collectors all finalized with exit 0; the mission and enclosing driver exited 1. The camera ended on the matching failed terminal result and declared tail: **405 exact RGB PPMs, all empty detection arrays, zero drops**, `recording_only_pass=true`. All PPM hashes, all 30 credited sources and all 362 distinct mission-processed sources were verified, with none missing. This is recording-integrity evidence, not recognition reliability, false-negative rate, confirmation or person-localization accuracy.

The actual post-terminal controller dump independently confirmed all six saved parameters were restored: XY 0.25, yaw 0.25, stateful true, movement radius 0.5, GoalAngle 0.5 and PathAngle 0.5. The first offline verifier incorrectly expected flat YAML keys and recorded null/false results. Its original output is retained as `parameter-restoration-check-v1-flat-parser.json`; a corrected parser of the **unchanged actual dump** verified all six. This changed no running parameter or acceptance gate.

Raw evidence is under `/tmp/cse180-validation/20261202-spin-braking-01`. Reproducible offline commands are:

```bash
ruby /tmp/cse180-prepare-spin-braking-analysis.rb trial-01
bash /tmp/cse180-spin-braking-trial-01-offline/run.sh
ruby /tmp/cse180-spin-stopping-analysis-v2.rb \
  /tmp/cse180-validation/20261202-spin-braking-01/trial-01 \
  /tmp/cse180-spin-braking-trial-01-offline/stopping-final-descent.json .1
ruby /tmp/cse180-spin-braking-trial-01-offline/navigation-tail.rb
```

[The evidence JSON](data/spin-braking-live-validation.json) retains the protocol, actual gates and return status, native/camera metadata, credited image joins, full motion summaries, stopping comparison, Navigate tail, corrected/restored parameter evidence and immutable raw/tool/output hashes. The detector log is represented by a fixed source-trace prefix, not a hash of its growing original. Native truth was used exclusively offline. Next work must address strict pose-estimate changes during arrival and turns with actual new evidence; the pose and source gates remain unchanged. Full-route execution, positive-person accuracy, report, archive/extraction and final acceptance remain outstanding.
