# Lifecycle-scope short mission: FAILED, 2026-12-02

The fresh-world short mission using identity
`3bbdc8bb7c7bcefd1708e40f57619d2bc410dfdedf92ccc5532c93f75fe87769`
**failed** `achieved_pose_gate_failed` after **11/16 views**. It did not
return home. The camera recorder also remained `partial_inputs`, exit 1.
No full mission, person localization, repeatable navigation, F5 clock-fault
recovery or acceptance PASS follows from this run.

Run: `/tmp/cse180-validation/20261202-lifecycle-scope-live01`.
The [evidence JSON](data/lifecycle-scope-live-validation-20261202.json)
pins the declared protocol, results, parameter dumps, raw/native recordings,
camera manifest and offline residual calculations.

## Actual configuration and outcome

Both lifecycle-manager parameter dumps show `bond_timeout: 15.0` and
`use_sim_time: true`; Search's clock watchdog remained three wall seconds.
This verifies delivery of those parameters during an ordinary short run,
not survival of the separate pause fault. AMCL retained range 8 m,
`DifferentialMotionModel`, all alphas 0.2 and its recorded laser weights.

The mission ran **329.355088637 wall /308.697 simulated seconds**. It
recorded home, qualified eight first-stop and three tight-stop headings,
then exhausted the strict pose check. Search reported stopped, navigation
parameter restoration, cancel responses and worker reaping all true.
No independent action/stop observer was part of this ordinary short run;
these cleanup fields are preserved as Search's report.

The first transit triggered one bounded scan-residual recovery: P90
0.869116863 m at source 181.002 s exceeded the unchanged 0.5 m limit.
Four legitimate no-motion requests preceded three healthy updates and
strict recovery at 184.608 s. No native truth was supplied to localization.

| Tight-stop gate event time (s) | Map-to-target XY (m) | Yaw error (rad) |
|---|---:|---:|
| 355.668 | 0.060099431 | 0.170451820 |
| 371.523 | 0.111119590 | 0.138683708 |
| 460.920 | 0.149256500 | 0.077763392 |

All three yaw errors were within 10 degrees; XY exceeded 0.05 m. The
last action returned success, but the independent Search pose gate still
failed. The raw failed result is retained unchanged.

## Motion residuals and useful localization correction

The offline analysis paired **598 distinct AMCL source updates**, with
native/odometric interpolation brackets no wider than 50 ms. Of 597
consecutive windows, 234 met the predeclared descriptive pure-turn
classification: odometric translation at most 1 micrometre and absolute
yaw at least 0.05 rad. Their native/body translation residual had median
**0.010143 mm**, P95 **0.134652 mm**, maximum **0.282905 mm**. Direct AMCL
position-step magnitudes had median **6.913 mm**, P95 **33.849 mm**,
maximum **110.658 mm**. These correlated windows are observations, not
independent noise-calibration trials.

The 13 complete pure-odometry spins had native net displacement at most
**0.379619 mm**. Their median odometric/native yaw ratio was **1.060429**;
changing alpha4 does not calibrate this yaw discrepancy. Refined analysis
also retains 194 rotation-associated translating windows, with body
translation residual median **0.046494 mm**, P95 **0.420756 mm** and
maximum **0.445977 mm**. This second classification includes smaller
moving updates triggered by yaw; it overlaps the main window categories.

Map movement is not necessarily spurious. Before the final spin, at
event time 451.482 s, physical distance to the target was **0.197508883 m**
while Search reported only **0.019325776 m**; interpolated map/native
error was **0.180508442 m**. At the failed gate at 460.920 s, physical
target distance remained **0.197095745 m**, while map/native error
improved to **0.063601156 m**. The localization estimate corrected toward
the physical pose. Event-time interpolation is diagnostic: these events
do not preserve the actual control-pose source stamp. It is not an exact
image-time comparison or evidence that alpha4 caused either failure or
correction. The [prospective motion-model trial](amcl-motion-noise-validation.md)
must retain useful correction, not merely apparent map stability.

The independent source-safety cohort covers **322 empty sources from
143.901–304.401 s**, not the final failure interval. Its refined exact
image-time map/native XY error was median **0.056888 m**, P95
**0.081442 m**, maximum **0.112252 m**. An earlier analysis paired only
303 sources because it truncated the native recording before startup;
the separate full-native refinement includes all 322. Both raw analysis
files are pinned, with this correction explicit. None of these robot-pose
numbers measures person-position accuracy.

## Camera and source evidence

Camera protocol v3, with seven simulated seconds of predeclared warmup,
received 673 array callbacks: 14 excluded during warmup, 659 processed
empty arrays, and **658 saved exact-source RGB frames**. It recorded no
positive arrays. The collection ended normally after the matching failed
mission and tail, without budget exhaustion or interruption, but
`recording_only_pass` remains false.

The actual manifest reports one RGB rejection as
`rgb_future_beyond_100ms` and one processed array as
`missing_exact_rgb_history`, both at **136.401 s**, after the warmup
cutoff of 134.287 s. These are two disposition counters involving the
same source, not two missing processed images. The manifest retains the
last source per reason rather than a full rejection timeline; it does not
provide the rejected RGB's exact arrival-clock offset. No post-warmup
loss is excused or relabeled.

Offline checks verified all **658 PPM headers, sizes and SHA-256 hashes**,
strict source ordering, 320×240 RGB8 metadata, equal detection/RGB stamps
and frames, and the matching source identity. Every **42 distinct credited
view sources** and all **605 distinct Search processing sources** join
to those saved frames. This supports review of the credited source images;
it does not turn the partial recorder into a passing capture.

The independent source-safety collector passed its limited source-contract
checks: 322 accepted empty arrays, 16 warmup exclusions, no post-warmup
rejections, exact matched depth timestamps, maximum decision age 0.348
simulated seconds and 2.0 simulated source images/s. Its B3 acceptance
claim, positive-box witness and production-no-fake-points verification
remain false. Native recording integrity passed with 20,723 samples,
maximum gap 24 ms and mission interval covered; this is recording
integrity, not mission success.

Keep this failed run and camera partial status intact. The next motion
model comparison requires a fresh, predeclared one-field profile and
repeated strict view/home and curved-transit observations. No source,
configuration, ROS/Gazebo, build or Git operation was performed to prepare
this evidence packet.
