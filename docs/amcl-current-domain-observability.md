# Current AMCL range and directional observability review

Closed source55 data show that the current 12 m likelihood field constrains
warehouse Y poorly at four sampled stationary poses. With the same actual
scans and model at 20 m, the high-score Y bands narrow substantially. This
supports **one prospective `laser_max_range: 12→20` trial**, keeping the motion
alphas, nonzero startup prior, calibrated track, navigation retry, ACK budget
and view/home gates unchanged. **No live R20 or particle-filter improvement
has been measured by this analysis.**

Baseline source:
`55edf2177e9f10bccf0ea700bde423ba3507473a791e6a9cb1cea7f0bbac8501`.
Its internally completed short mission failed the independent pose guard;
this diagnostic does not turn that run into a pass.

## Sensor-only selection and comparison

Five temporal quantiles were selected from 17 actual AMCL timestamps whose
bracketing odometry samples were within 50 ms and stationary at ≤0.01 m/s /
≤0.02 rad/s. Each scan has the **exact same source stamp as its AMCL estimate**;
the selected raw CDR decoder also matches the separately decoded first scan.
Selection used odometry, timestamps and AMCL means, with no native position or
error input.

The pure C++ evaluator creates no ROS node and calls no simulator API. It uses
the installed `libmap_lib.so` distance field, packed 5-byte cells, exact AMCL
map rounding, original laser extrinsics and `1+sum(pz³)` likelihood formula.
Five older reference cases reproduce the earlier independently verified scalar
scores and beam counts within 1e−10. Those are five new cross-checks, not 685
new tests.

Each source uses a grid centered on its recorded AMCL mean: ±0.75 m in XY at
0.025 m spacing and yaw offsets −0.02…+0.02 rad at 0.01 rad spacing. R12 uses
the actual 180-beam index policy, sigma 0.2, z_hit/z_rand 0.5/0.5 and 2 m
obstacle-distance cap. Grid, inputs and outputs were sealed before native
post-scoring. A predeclared weak/ambiguous-score diagnostic triggered the
same-source R20 comparison; it is not a new localization acceptance criterion.

| Scan source, sim s | Used beams R12→R20 | 99%-of-peak Y width, m R12→R20 | Weak XY curvature R12→R20 |
| --- | ---: | ---: | ---: |
| 177.801 | 139→146 | 1.150→0.175 | 0.493→1.917 |
| 243.000 | 140→155 | 1.150→0.150 | 0.252→3.041 |
| 403.902 | 142→149 | 1.350→0.300 | 0.729→2.042 |
| 476.502 | 140→149 | 1.475→0.150 | 1.415→2.565 |
| 626.502 | 92→110 | 0.125→0.100 | 4.087→9.078 |

At the first four R12 sources, the high-score X envelope spans only 0–0.025 m.
A second sampled pose at least 0.25 m away retains 99.12–99.46% of the peak
score. The weak curvature directions are almost entirely Y. This explains
how small scalar endpoint residuals can coexist with substantial directional
ambiguity; it does not establish a calibrated uncertainty bound.

R20 changes **both** accepted actual rays and the uniform term
`z_rand/range_max`, from `0.5/12` to `0.5/20`. Do not attribute all curvature
gain solely to new rays. The normalized negative finite-difference Hessian
uses a 0.05 m step on a quantized field; it is not Fisher information, a
particle covariance, a global uniqueness proof or an accuracy guarantee.
The last source's optimum touches the yaw-grid boundary, retained explicitly.

## Held-out native scoring

Only after the sensor-only results were sealed were native root poses
interpolated at those five exact source times, using brackets no wider than
18 ms. These are independent validation coordinates; no fitted pose or grid
offset was sent to TF, initialization, navigation or localization.

| Source, sim s | Actual AMCL XY difference, m | R12 sampled optimum XY difference, m | R20 sampled optimum XY difference, m |
| --- | ---: | ---: | ---: |
| 177.801 | 0.261733 | 0.075470 | 0.045766 |
| 243.000 | 0.260077 | 0.080854 | 0.056714 |
| 403.902 | 0.453394 | 0.066885 | 0.046995 |
| 476.502 | 0.529958 | 0.052014 | 0.057421 |
| 626.502 | 0.557410 | 0.082840 | 0.101753 |

The optima are diagnostic map-registration candidates, **not observed corrected
AMCL estimates or person-localization results**. The native pose itself does
not outrank the actual AMCL mean in the first four R12 scores; map/model
position offsets and X sensitivity remain. The objective maximum must not be
called exact truth.

At held-out native poses, additional R20 rays have nearest-map-obstacle distance
≤0.20 m for 7/7, 7/15, 7/7, 9/9 and 17/18 rays respectively. Preserve the bad
returns: the second source has eight poor added rays, median 0.75 m and a 2 m
cap; the last has one 2 m cap outlier. This comparison does not show that every
20 m return, warehouse pose or heading is valid. Range20 is a targeted model
experiment, not a newly measured person-detection range. Detector and usable
RGB-D localization ranges are unchanged.

## Startup and motion-noise mechanism

The new55 and prior713 home means agree within 3.6e−15 m/rad and have identical
covariance. Initial marginal standard deviations are approximately 0.093 m in X
and 0.441 m in Y. Native validation at the new home event gives initial map-minus-
native offset `(0.077434,0.156561)` m. A different initial filtered draw does not
explain the later difference between these runs.

The pinned Nav2 1.3.12 differential model draws zero-mean Gaussian perturbations
with variances:

- Rotation1: `alpha1*r1² + alpha2*d²`.
- Translation: `alpha3*d² + alpha4*r1² + alpha4*r2²`.
- Rotation2: `alpha1*r2² + alpha2*d²`.

Here the rotation-noise angles use the smaller distance to zero or π; the
first rotation is zero for translation below 0.01 m. These formulas apply per
actual odometric filter update. With current values, a hypothetical 0.05 m
straight increment gives 7.07 mm translation sigma and 22.36 mrad for each
rotation; a 0.05 rad pure turn gives 1.58 mm translation sigma. These are
formula examples, not measured residuals or a deterministic signed bias.

With resampling every update and recovery alphas zero, the implementation copies
existing particle poses through discrete sampling; it adds no Gaussian jitter
or random-pose hypotheses. No-motion updates can reweight/resample existing
support without supplying new odometric support. Noise, resampling and weak
observability can therefore matter even when odometry is reasonably accurate,
but this analysis does not isolate a particular alpha as the cause. The source
also resets `drand48` during Gaussian allocation with an incremented static
seed. No seed change or favorable-start selection is proposed.

Pure-Spin and one-meter straight calibration do not prove every mixed-motion
error model. If the single justified R20 trial still drifts, the next legitimate
measurement is source-time SE2 scan registration versus odometry in sufficiently
constrained geometry, rejecting ambiguous intervals before fitting motion noise.
Do not substitute another blind alpha sweep, a truth-derived offset or a
Gazebo-seeded localization repair.

## Reproduction and evidence

The frozen offline bundle is
`/tmp/cse180-amcl-current55-objective-20261202`. Its preparation checks finalized
recorder exits, dead PID tokens and absence of writable canonical bag handles
before SQLite inspection. Canonical recordings were never modified.

The actual steps were `prepare.py`, `decode-selected.rb`, compilation of
`objective.cpp`, five scalar reference checks, R12 evaluation, the saved
`R20-decision-before-native.json`, R20 evaluation, `before-native-seal.json`,
then `prepare-native-postscore.py` and the separate `native-postscore.cpp`.
The C++ programs link only the installed map library and standard C++ libraries.
[The evidence JSON](data/amcl-current-domain-observability-20261202.json) pins
44 source/input/output artifacts and retains full grids' mode/profile summaries,
curvatures, actual ray indices, held-out scores, startup covariance and limitations.
A finite diagnostic, an internally completed short route and an unrun profile
change cannot establish full search, coverage, reliability or final acceptance.
