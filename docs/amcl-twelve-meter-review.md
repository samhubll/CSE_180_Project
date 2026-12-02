# AMCL model and twelve-meter range review

Offline evidence supported testing the existing likelihood-field model with
`laser_max_range:12.0`, but the subsequent live trial **failed 0/16 views**
with `localization_recovery_wall_timeout` after 100.802256 wall seconds.
The candidate is **not validated for adoption**. The [evidence JSON](data/amcl-twelve-meter-review.json)
retains the preceding offline reasoning and identifies the later failure
separately; favorable static scores do not override its actual result.

## Physical range evidence

On 104 retained source-time scans from closed source `5e03ea67…`, the
independent native-physical endpoint diagnostic measured:

| Range band | Actual finite rays | Maximum per-source median /P90 |
|---|---:|---:|
| (8,10] m | 1,175 | 0.075 /0.120 m |
| (10,12] m | 789 | 0.090 /0.150 m |
| (12,16] m | 1,841 | 1.307 /2.742 m |
| (16,20] m | 649 | 3 m /3 m diagnostic cap |

Cumulative ≤12 m contains 26,200 real endpoints; its maximum per-source
median/P90 is 0.060/0.090 m. This uses all 360 raw indices and the existing
**CSE known-map chamfer diagnostic**, excluding unknown/off-map endpoints.
It is not AMCL likelihood, a particle-filter replay, every raw scan or a
whole-warehouse sensor guarantee. Native poses are offline scoring inputs.

## Same-scan objective comparison

The separate objective audit uses the **installed AMCL Euclidean distance
field**, calling `libmap_lib.so`'s `map_update_cspace(2.0)` with its actual
packed five-byte cell layout and map-coordinate rounding. It compares the
[versioned LF model](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/sensors/laser/likelihood_field_model.cpp)
and [LF probability model](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/sensors/laser/likelihood_field_model_prob.cpp).
With beam skipping disabled their aggregations are `1+sum(pz³)` and
`sum(log(pz))`, respectively; the latter preserves the product's ranking.
Both retain `z_hit=z_rand=0.5`, `sigma_hit=0.2`, and the configured 180 beams.
For these 360-ray scans both models select the same indices 0,2,…,358.
Changing maximum range changes included beams **and** the uniform term:
0.0625 at 8 m, 0.0416667 at 12 m.

Only 22 of the 104 selected scans have an exactly matching recorded AMCL
mean timestamp. For each mean the fixed candidate grid uses XY offsets
±0.4 m at 0.025 m spacing and yaw offsets ±0.08 rad at 0.02 rad spacing:
**9,801 poses**, generated without truth. Native poses score results and
are excluded from candidate maximization. Baseline means had native XY
median/P95/max error 0.1289/0.4161/0.4417 m.

| Range /model | Grid-best native XY median /P95 /max |
|---|---:|
| 8 m /LF | 0.0663 /0.0849 /0.0889 m |
| 8 m /LF probability | 0.0653 /0.0847 /0.0889 m |
| 12 m /LF | 0.0653 /0.0791 /0.0889 m |
| 12 m /LF probability | 0.0653 /0.0791 /0.0889 m |
| 20 m /LF | 0.0653 /0.0791 /0.0813 m |
| 20 m /LF probability | 0.0663 /0.1049 /0.1133 m |

There is no material grid evidence for switching to LF probability. The
12 m LF result offers only modest tail improvement; it is not a fitted
optimum. Grid winners improve 20/22 means, including all 16 means with
initial error above 0.1 m, but native truth itself outranks the recorded
mean in only 8/22 cases at 12 m. Static map/sensor bias remains. One winner
hits the XY grid boundary and one hits the yaw boundary; no continuous
optimum is proved.

Unlike the CSE support diagnostic, these AMCL models use the distance field
inside unknown cells, with no separate unknown-cell rejection. Up to about
15% of winning-pose rays end in unknown cells; none of the 8/12 m winners'
selected rays is off-map. Off-map endpoints use maximum obstacle distance.
The grid omits particle proposals, motion priors, resampling, moving objects
and live convergence. Multiplying probabilities can sharpen wrong constraints
as well as correct ones. Five independent scalar evaluations and associated
input/grid checks passed **685 checks**; this verifies computation, not PF
behavior or accuracy acceptance.

## Subsequent actual failure and limits

The fresh 12 m run uses source
`d7a069b7a8c2c703fc39720d019685d9112e17e747b225e27687180854cbdd2b` at
`/tmp/cse180-validation/20261202-hour-range12-01/trial-01/`. Mission/driver
exits are 1; recorder/native/camera/source-safety exits are 0. Search stopped
and recorded cancellation, worker reaping and seven-parameter restoration.
It earned **zero** views, so credited-view native accuracy is **UNVERIFIED**,
not a vacuous pass. Its closed scan/native analysis is recorded separately.
This is a finite integration failure, not an isolated causal A/B experiment.
Search health range and measured camera-person range remain 8 m; the review
does not justify raising either or weakening health/person/view/home gates.

Reproduce the frozen offline computations without ROS, using Python 3.12.3,
NumPy 1.26.4 and the pinned installed library/raw closed-data inputs:

```bash
nice -n 15 python3 /tmp/cse180-likelihood-objective-20261202/analyze.py
nice -n 15 python3 /tmp/cse180-likelihood-objective-20261202/verify.py
```

The JSON pins both scripts, results, field array, primary-source snapshots
and the independent range-band bundle. Preserve prior artifacts before any
rerun. No production source, runtime setting, live process, Git operation or
workspace build was changed to prepare this review. No further tuning or
mission/coverage/person PASS follows from it.
