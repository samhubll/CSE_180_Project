# Effective-track candidate: build verified, live qualification pending

A frozen scan-only rotation audit supports testing an effective DiffDrive
track of **0.246474077 m**, replacing the plugin's 0.233 m field. Physical
wheel joint positions, radius 0.03575 m, collision geometry, friction and
sensors remain stock. This is a measured kinematic candidate, not a physical
track typo or completed calibration. [The evidence record](data/drive-calibration-review.json)
pins the closed fit, generator checks, prescribed build and actual advertised
robot description. No completed live calibration result is included here.

Sixteen successful pure-turn intervals from closed source `5e03ea67…` were
selected without native positions. The frozen C++ registration input contains
only real source-stamped scan geometry/ranges; it receives no map, odometry
angle or native pose. The known laser lever (−0.04,0) m and mount yaw π/2 are
included. Encoder odometry is interpolated at the exact chosen image-independent
scan stamps, with brackets at most 50 ms on each side. Native is scored only
after the sensor estimate is frozen.

| Locked fitting domain | Accepted | Median encoder/scan yaw | Effective track |
| --- | ---: | ---: | ---: |
| 0.5 < range < 8 m, known lever | 16/16 | 1.0578286559 | 0.2464740768 m |
| 0.5 < range < 12 m, known lever | 16/16 | 1.0577611498 | 0.2464583479 m |

The 8 m ratio's descriptive 5th–95th percentiles are 1.052359–1.061455.
Fourteen turns are positive and two negative, sharing one history and two main
scan locations; these are not confidence intervals or held-out validation.
Registration retains support ≥60 and ≥65%, median residual ≤0.05 m and a
competing minimum at least twice max(best cost,1 µm). **24/24 analytic checks**
passed, including signed/wrapped turns, lever compensation, missing/outlier
rays and ambiguous/sparse rejection. Afterwards, the 8 m scan/native yaw error
was median 0.000678 rad, max 0.001779 rad. Applying the sensor fit to the same
cohort gives encoder/native yaw error median 0.001389 rad, max 0.011467 rad;
this retrospective result does not prove fresh performance.

The build-time Ruby generator expands stock xacro and pins all 13 upstream
xacro hashes plus the full expanded semantic tree. It replaces one DiffDrive
field, restores that field in memory, then requires the complete tree to equal
stock. **16/16 semantic mutation checks** passed, including rejection of
changes to physical wheel joints, radius, camera mount, collisions and friction.
The actual course's second xacro pass preserves that one-field difference;
corrupt upstream pins fail before output files are written. **9/9 offline
launch checks** verify the reviewed candidate default, explicit stock option,
explicit `robot_sdf` precedence, forced simulated time and 23 unchanged course
arguments. The [description guide](../search/description/README.md) documents
selection and provenance. This review does not alter that source/CID.

The prescribed build for source
`7132444e9f3256c3976f0610ae8d735dba16d157ffecf75ad1bda66f0b705f9d`
returned zero. Search reported **216 tests, zero errors/failures/skips**;
detector reported 3 tests with zero errors/failures and one existing skip.
Those 216 include the generated-description tests; repeated standalone checks
are not additional independent cases. The actual RSP description was saved
and independently rechecked against pinned stock: only the plugin separation
differs, its value is 0.246474077 m, and physical geometry is unchanged. This
verifies the advertised description, not physical calibration or accuracy.

Gazebo DiffDrive uses separation for **both commanded wheel speeds and encoder
odometry**. Physical angular response can change; this is not an odometry-only
gain. AMCL remains the map pose source, with no new odometry/TF authority,
truth seed or person input. Fresh positive/negative quarter turns and a 1 m
backup are predeclared: each 8 m encoder/scan ratio must lie in [0.99,1.01],
registration gates remain unchanged, in-place native excursion must be ≤0.02 m,
and backup odom/native horizontal displacement ratio must be in [0.99,1.01].
The four-turn/backup qualification is **UNRUN in this evidence packet**.
Straight/curved behavior, native credited-pose accuracy, two 16-view/home
trials, full missions and required faults remain separate acceptance checks.

Reproduce the frozen offline fit using a new output rather than overwriting
its evidence (C++17/nlohmann JSON, Python/NumPy for the archived scoring):

```bash
b=/tmp/cse180-scan-yaw-calibration-20261202
nice -n15 "$b/scan-yaw-v2" "$b/input.json" /tmp/REPLACE_NEW_scan-estimates.json
```

The archived `prepare.py`, `score-exact.py`, source, synthetic cases and input
hashes are pinned in the record. Generation and semantic-test commands are in
the description guide and `/tmp/cse180-calibrated-description-20261202/README.md`.
Raw fit/calibration bundles remain outside Git and must be included in the
later workspace archive. No live calibration or mission PASS is inferred from
the build or this offline fit.
