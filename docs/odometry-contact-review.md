# Offline review of wheel odometry and scan agreement

Fresh02 contains a repeatable **within-run angular bias** after actual stops.
It does not identify a replacement wheel radius, track, friction coefficient
or AMCL noise model. No production or simulator setting changed in this review.
The [compact record](data/odometry-stop-qualified-spins-20261201.json) hashes
the raw inputs, derived CSVs, calculation code, installed robot description
and map. Its production context is `02d1e0fd847575a52a67c44b70fc65f7e8df1d12f1ada836c674cd1b37e546a6`.

## Stop-qualified observations

The original [diagnostic](odometry-validation.md) uses source-time matching
and one initial SE(2) alignment without later refitting or scale correction.
This exploratory follow-up uses each closed spin's supervisor envelope only
to select windows: **[start−0.8,start−0.2]** and **[end+0.2,end+0.8]** simulated
seconds. Each window must contain at least 10 matched samples spanning 0.5 s,
with maximum native translation speed <0.002 m/s and maximum native and
odometry angular speeds <0.01 rad/s. These criteria were selected before
this calculation, **after the original motion experiment**. They are not new
acceptance criteria or a predeclared calibration experiment.

All eight spin pairs qualify, with 43–69 samples per window. The recorded
pose differences within these selected stopped windows are zero. Turn is
the wrapped difference between the conventional median yaw in each window;
the JSON retains their actual source-time bounds, support and maximum speeds.

| Action start (sim s) | Native turn (rad) | Odom turn (rad) | Odom/native |
| ---: | ---: | ---: | ---: |
| 67.392 | 0.815858 | 0.853576 | 1.046231 |
| 73.443 | 0.783244 | 0.814092 | 1.039385 |
| 79.374 | 0.755833 | 0.789701 | 1.044809 |
| 85.251 | 0.792975 | 0.826188 | 1.041884 |
| 91.164 | 0.818112 | 0.856163 | 1.046510 |
| 97.680 | 0.748181 | 0.777150 | 1.038719 |
| 103.524 | 0.804338 | 0.841409 | 1.046089 |
| 202.413 | 0.865566 | 0.906000 | 1.046713 |

The conventional median ratio is **1.045449**, range **1.038719–1.046713**.
Thus odometry records 3.87–4.67% more positive rotation in these eight cases.
This persists after both measured motions stop; transient arrival latency
alone cannot explain it. All turns have the same sign, so opposite-direction
symmetry is unmeasured. No coefficient is fitted or installed.

Across the matched trajectory, native and odometry path lengths are
**9.586143/9.586277 m**, while signed turns are **5.497896/5.859860 rad**.
Maximum aligned odometry errors are **0.722252 m /0.367402 rad**. Angular bias
followed by translation can rotate the reconstructed path even when path
length agrees closely; this is consistent with the observed drift, not a
complete causal decomposition.

## What the robot description and integration establish

The active minimal TB4 model puts wheel centers **0.233 m** apart, with
cylindrical collision radii **0.03575 m** and width **0.015 m**. DiffDrive's
`wheel_separation` and `wheel_radius` are exactly **0.233/0.03575 m**. There is
no parameter-versus-collision geometry mismatch in those files. Wheel
friction is `mu1=mu2=1.0`; the spherical caster uses `0.1/0.1`.

Wheel-center height in the model is `−0.0275+0.0035+0.0642=0.0402 m`.
The measured median model-root z is −0.00444965 m, giving approximately
0.03575035 m above the floor. That settling offset agrees with the wheel
radius; it is not evidence of a smaller effective radius.

The upstream [Gazebo DiffDrive implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/diff_drive/DiffDrive.cc#L479)
reads left/right **joint positions** and integrates odometry before throttling
publication. Its [odometry integrator](https://github.com/gazebosim/gz-math/blob/gz-math7/src/DiffDriveOdometry.cc#L106)
uses wheel-radius-scaled increments, heading increment `(right−left)/track`
and exact arc integration, with a small-angle midpoint fallback. It does not
substitute physical world pose. Publication frequency alone therefore does
not explain a persistent turn-scale difference. The ROS bridge forwards
Gazebo odometry; MRTP Navigator sends Nav2 action goals rather than integrating
or publishing `/odom`.

Wheel/contact slip or other physical-model effects are compatible with
encoder-versus-world turn differences. These captures do not include wheel
joint/contact-force measurements and cannot isolate that mechanism. One run
also cannot estimate stochastic motion-noise alphas. A calibration decision
would need separately declared repeated positive/negative stopped turns and
straight travel, with wheel states and independent native poses retained.

## Low scan residual does not establish world-position accuracy

At image source **185.400 s**, native position is `(3.834172,−15.932432)` and
map/TF position is `(3.879523,−15.403853)`: error **0.530521 m**, mostly
**+0.528579 m in y**, while yaw error is only **0.000804 rad**. The collector
labels this image stationary under its speed threshold. The neighboring
logged scan at **185.202 s** has median **0.0 m**, P90 **0.030 m**, and
**136/148 known/finite hits**. These are distinct source times, 0.198 s apart.

The distance-field check measures transformed scan endpoints against their
nearest occupied map cells, using known finite endpoints. It does not measure
physical pose error or require unique feature correspondences. At this
location the map has long north–south shelf surfaces; the observed error is
almost parallel to those surfaces. Such geometry can preserve endpoint
agreement along the aisle. That is a geometric explanation consistent with
the evidence, not proof of the exact cause of this run's map offset. Map
fidelity and localizer ambiguity have not been separated by this analysis.
Strict scan/covariance gates and independent world/person scoring remain
necessary; these results do not issue a mission or localization-accuracy PASS.

## Reproduce the bounded calculation

The small [Ruby calculator](validation-tools/qualify-odometry-spins.rb) reads
finalized offline files only. It requires the retained raw capture and the
existing analyzer's CSVs; it creates a new output and refuses overwriting.

```bash
ruby docs/validation-tools/qualify-odometry-spins.rb \
  /tmp/cse180-validation/20261201-odometry-01/candidate-fresh-02 \
  /tmp/odometry-stop-qualified-spins-review.json
```

Ruby syntax validation and this exact calculation completed successfully.
The record preserves original diagnostic failures; it changes no acceptance
gate, runtime source-time matching, TF behavior or coverage claim.
