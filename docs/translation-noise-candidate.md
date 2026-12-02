# Prospective AMCL translation-noise candidate

A fresh-world trial of `alpha3=0.001` and `alpha4=0.001` is a defensible
**calibration candidate**, not a fitted model or verified improvement. Both
are currently 0.2 in the finalized baseline. Retain alpha1/2/5 at 0.2 and all
laser, heading, stopped/dwell, view/home/person, timing and retry criteria.
The candidate is **UNRUN in this packet**; its own frozen source identity,
effective parameter dump and repeated actual validation are required.

The [evidence JSON](data/translation-noise-candidate-20261202.json) pins the
versioned model source, finalized inputs, exact motion statistics and retained
failures. Native Gazebo poses are offline validation inputs only. They must
not initialize AMCL or enter navigation, detection or runtime localization.

## Model calculation

Installed AMCL reports version `1.3.12-1noble.20260615.153115`. The
[versioned DifferentialMotionModel source](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/motion_model/differential_motion_model.cpp)
samples translation with variance

`alpha3*d² + alpha4*r1_noise² + alpha4*r2_noise²`.

For translation below 0.01 m it sets the first rotation to zero. Each rotation
noise angle uses the smaller wrapped distance to zero or π, treating forward
and backward travel symmetrically. The following are illustrative **per-update
proposal standard deviations**, not measured map-position errors:

| Odometry increment | Both alphas 0.2 | Both alphas 0.001 |
|---|---:|---:|
| Straight 0.05 m | 22.361 mm | 1.581 mm |
| Pure small turn 0.05 rad | 22.361 mm | 1.581 mm |
| 0.05 m with `r1_noise=0`, `r2_noise=0.05` rad | 31.623 mm | 2.236 mm |

Both translation terms have 200 times less variance, about 14.14 times less
standard deviation. Actual update sizes vary. Alpha1/2 still control sampled
rotational noise, and the configured differential model does not use alpha5.
Changing these translation terms does not calibrate the measured yaw scale
error or eliminate position effects from angular uncertainty and laser
weighting/resampling. The saved upstream source is pinned separately; exact
installed binary/source equivalence was not checked.

Reproduce the arithmetic without ROS:

```bash
python3 - <<'PY'
from math import sqrt
for d, r1, r2 in [(0.05, 0, 0), (0, 0, 0.05), (0.05, 0, 0.05)]:
    print(*(sqrt(a*(d*d+r1*r1+r2*r2)) for a in [0.2, 0.001]))
PY
```

## What the current baseline actually measured

Finalized source `62040887…`, run
`20261202-position-heading-policy-01/trial-01`, failed
`achieved_pose_gate_failed` at **8/16** views. Native and bag recorders exited
0. All 733 distinct recorded AMCL sources paired with native/odom brackets
within 50 ms; these are correlated update windows, not independent trials.

| Recorded window category | Count | Translation-vector residual P95 /max |
|---|---:|---:|
| Near-straight travel, odom distance ≥0.05 m | 140 | 0.217 /0.369 mm |
| Curved travel, distance ≥0.05 m and yaw ≥0.05 rad | 6 | 0.355 /0.355 mm |
| Broader turning/travel, distance >1 µm and yaw ≥0.05 rad | 354 | 0.420 /0.546 mm |
| Odom-pure turn, distance ≤1 µm and yaw ≥0.05 rad | 207 | 0.164 /0.321 mm |

The near-straight median odom increment was **0.069245 m**, not exactly
0.05 m. Rotation-triggered travel updates can be much shorter. The proposed
1.581 mm reference scale exceeds these observed residual P95 values, but
comparing a proposal sigma with finite residual quantiles does **not** fit a
Gaussian distribution, establish a statistical safety bound or cover unseen
slip. Six long curved windows are especially limited evidence.

For the two failed tight alignment intervals:

| Event-time interval, simulated s | Physical net XY | Map Y shift | Map/native XY error before →after | Final map-to-target XY |
|---|---:|---:|---:|---:|
| 350.181–358.656 | 0.512 mm | +0.123778 m | 0.077602 →0.078465 m | 0.115436 m |
| 403.881–413.085 | 0.366 mm | +0.186734 m | 0.103919 →0.103252 m | 0.198514 m |

Those large map shifts did not substantially reduce error magnitude in these
intervals. They do not prove proposal noise caused the shifts. Arrival/gate
events lack the control pose's source stamp; these are literal event-time
interpolated diagnostics. The exact-image-time source cohort covers only the
earlier 76.401–215.901 s interval, not those later alignment episodes.

## Risks and the required next comparison

The earlier [alpha4-only retained-state trial](alpha4-candidate-validation.md)
failed, retained yaw-coasting problems and reached 0.390650 m cohort XY error;
it already started with 0.090292 m error. Preserve that adverse result without
attributing its cause to alpha4 alone. Conversely, an [earlier failed Spin](amcl-motion-noise-validation.md)
improved map/native error from 0.180508 to 0.063601 m: some map shifts are
useful corrections. Lower noise can suppress those corrections or make a
wrong estimate appear stable. Two changed fields also prevent isolated
single-parameter attribution.

Predeclare two two-stop, 16-view/home repetitions after ordinary fresh course
initialization, with the new identity and effective parameters recorded before
motion. Preserve all current gates, deadlines and retries. Record actual
curved transits and every credited image-time pose, reporting native/map XY
and yaw error by phase, sample gaps, motion/update sizes, scan health, stopped
checks and all seven restored parameters. Compare physical positioning and
useful correction as well as gate stability. Retain either failure; do not
select only favorable windows or restore the old failure to a pass.

Quieter map estimates or two smoke passes alone cannot establish full-route
execution, warehouse coverage or person accuracy. This packet changes only
documentation; it opens no SQLite database and modifies no runtime settings.
