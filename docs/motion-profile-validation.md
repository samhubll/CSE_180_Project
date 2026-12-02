# Motion profile 01: measured subset, failed mission

The declared gentle-motion candidate **failed 8/16 views** with
`localization_recovery_wall_timeout` after **441.550027 wall seconds**
(277.533 simulated seconds). Home was not reached. The observed physical
tilt/height subset fits its declared domain, but odometry and map-position
diagnostics fail their limits. These limits are retained as a versioned candidate
for the next controller trial in [warehouse.yaml](../search/config/warehouse.yaml).
Final mission, person-accuracy and complete-coverage acceptance remain unverified.

The [compact measured record](data/motion-profile-01-20261202.json) preserves
declarations, actual parameter snapshots, original failure/source flags,
matching counts, tool/input hashes and the workload intervention. Runtime
source identity is
`ff229842901babc627e79cda4578ffb0b0c73c5e4efd60f3491cb5e9eb6168ca`.

## Declared configuration

The motion declaration predates execution at **2026-12-02 00:05:16 UTC**.
All **11 changes** below match the saved pre-mission node parameter dumps.

| Node | Parameter | Before | Candidate |
| --- | --- | --- | --- |
| controller_server | `FollowPath.ax_max` | 3.0 | 0.2 |
| controller_server | `FollowPath.ax_min` | −3.0 | −0.2 |
| controller_server | `FollowPath.az_max` | 3.5 | 0.5 |
| controller_server | `FollowPath.vx_max` | 0.5 | 0.35 |
| controller_server | `FollowPath.wz_max` | 1.9 | 0.7 |
| behavior_server | `max_rotational_vel` | 1.0 | 0.6 |
| behavior_server | `rotational_acc_lim` | 3.2 | 0.5 |
| velocity_smoother | `max_velocity` | [0.5,0,2.0] | [0.35,0,0.7] |
| velocity_smoother | `min_velocity` | [−0.5,0,−2.0] | [−0.35,0,−0.7] |
| velocity_smoother | `max_accel` | [2.5,0,3.2] | [0.2,0,0.5] |
| velocity_smoother | `max_decel` | [−2.5,0,−3.2] | [−0.2,0,−0.5] |

Linear units are m/s or m/s²; angular units are rad/s or rad/s². AMCL retains
the experimental laser-update settings `max_beams=180`,
`update_min_d=0.05 m`, `update_min_a=0.05 rad`, and all five alphas at 0.2.
Strict pose, covariance, scan and source-time requirements were not relaxed.
The existing per-action tight-goal policy uses outer XY **0.05 m**, inner XY
**0.02 m**, final-yaw activation **0.02 m**, and stateless goal checking.
`PathAngleCritic.threshold_to_consider` remains **0.5 m** in this run; the
later matching-handoff candidate is not tested by these measurements.

## Independent physical and localization measurements

The diagnostic manifest at **00:08:30 UTC** requires at least 3 m matched
odometry travel and π cumulative turn. The unchanged C++ analyzer performs
one initial native/odometry planar alignment, never refits, interpolates
only within its 0.05 s source-time brackets, and compares map poses directly
with native world under the course map=world assignment. All **18** existing
math checks pass. Analyzer exit zero means computation completed;
`diagnostic_status` is **`EXCEEDS_DECLARED_LIMITS`**.

| Diagnostic | Median | P95 | Maximum | Declared P95 limit |
| --- | ---: | ---: | ---: | ---: |
| Initially aligned odometry XY (m) | 0.077364 | **0.878680** | 0.946700 | 0.10 |
| Initially aligned odometry yaw (rad) | 0.103197 | **0.473709** | 0.473827 | 0.05 |
| Direct map/world XY (m) | 0.161626 | **0.377418** | 0.403639 | 0.25 |
| Direct map/world yaw (rad) | 0.009482 | **0.032008** | 0.045548 | 0.05 |

Matched motion qualifies: **11.817886 m /16.878679 rad** in odometry.
**20,072/20,101 native samples** match odometry; 29 lack an upper bracket.
**497/498 processed-image poses** match native truth; one lacks an upper
bracket. Native capture spans **251.217 simulated seconds**, ending at
**283.920 s**; mission completion is **326.541 s**. No native error bound is
claimed for the uncovered final recovery/cleanup interval. Odometry contains
6,979 valid samples; native coverage also misses its small leading boundary.

Across the **20,101 captured native poses**, body-up tilt is
**0.229294–0.720186°**, within the predeclared observed maximum **2°**.
Composing the declared rigid camera mount `(-0.0596,0,0.24353)` with those
poses gives height **0.238297–0.238845 m**, inside declared **0.20–0.30 m**.
These are observed native-subset results under that fixed-mount assumption,
not bounds on all future motion, proof of planar virtual-TF accuracy, or E7.
No odometry geometry, friction, noise model or AMCL alpha is fitted here.

## Source contracts and the workload intervention

Both collectors completed their independently declared durations with a
**2.0 simulated-second warmup**. Detector/search confidence thresholds are
both **0.5**; matched depth tolerance is **0.02 simulated seconds**.

| Cohort | Distinct processed images | Motion/stationary | Simulated processing Hz | Arrival-age median/P95/max (sim s) | A4 /B3 /overall |
| --- | ---: | ---: | ---: | --- | --- |
| 420 wall seconds | 498 | 275 /223 | 1.995984 | 0.306 /0.384 /0.591 | true /**false** /**false** |
| Predeclared 90 wall seconds | 67 | 61 /6 | 2.000000 | 0.291 /0.360 /0.492 | true /true /true |

The 90-second cohort was declared at **00:08:38 UTC**, armed for the actual
`home_recorded` event. It is a separate bounded cohort, not a replacement for
the failed 420-second result. All retained arrays are empty; these records
do not measure person recognition, confirmation or localization accuracy.

The long collector rejects source **240.402 s** as `depth_match_missing`:
its nearest retained depth is **240.501 s** (99 ms away), while source-time
TF is available. This is well after warmup, not a startup exclusion. The
collector's missing depth observation does not establish that production
search also lacked that sample. The original B3/overall failures remain;
the short passing cohort does not erase them.

At **00:10:49–00:10:52 UTC**, the separate workload cleanup removed **three
verified orphan Gazebo GUI clients**, preserving the current GUI/server.
Its recorded mission point is **55.304573 wall seconds /65.295 simulated
seconds**, during the first transit and before any completed view. It changed
no sensor, TF, controller or motion parameter, but it changed workload.
Performance comparisons must respect that intervention. These aggregates
cannot attribute latency, rate or accuracy changes solely to the profile;
the path, duration, initial state and resource history also differ from earlier
runs.

## Failure and next test

The first ordinary Navigate aborts after **61.948449 wall seconds**; its
bounded retry succeeds in **61.605794 wall seconds**, followed by eight
credited views. Tight Navigate starts at **209.689009 wall seconds**. Existing
TF2 output at **253.656–257.832 simulated seconds** places map pose near
`(3.947,-15.528,-0.403)` against goal `(3.875,-15.655,0)`: approximately
**0.146 m XY error** and **1.68 rad bearing-to-position error**, derived from
the text's rounded values. These are not native-world error measurements.

That Navigate is interrupted after **199.767237 wall seconds** by the
localization safety pause. The triggering scan has P90 **0.639411 m**,
above the unchanged **0.5 m** requirement. Ten bounded no-motion requests
produce no qualifying healthy-source sequence; recovery times out after
**30.050605 wall seconds**. The result reports stopped motion and successful
cancellation responses, parameter restoration and worker reaping. Home's
`−1` error sentinels remain unverified, not measured distances.

The next candidate should test the matched heading-to-position/final-yaw
handoff with fresh declared evidence and the same strict gates. This failed
run does not establish that handoff's effectiveness or select the gentle
profile for a full mission.

Reproduce the arithmetic from retained finalized inputs without ROS:

```bash
motion_run=/tmp/cse180-validation/20261202-motion-01
/tmp/cse180-global-package/odometry_analysis --self-test
nice -n 15 /tmp/cse180-global-package/odometry_analysis \
  "$motion_run/manifest.json" "$motion_run/odometry.json" \
  "$motion_run/native-poses.jsonl" "$motion_run/source-poses.json" \
  /tmp/motion-profile-01-replay.json "$motion_run/mission.json.events.jsonl"
```
