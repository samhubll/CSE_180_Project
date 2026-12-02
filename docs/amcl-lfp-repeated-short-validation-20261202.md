# LFP repeated short validation: one pass, one failure, 2026-12-02

The two-run qualification of source `8a1913b4…` **failed**: trial 1 passed,
while trial 2 exceeded the unchanged **0.25 m** independent Native limit at
30 of its 57 credited image sources. Both missions internally completed
16/16 views and returned home; those internal results do not override the
independent accuracy failure. No full mission, E7 or person-detection pass follows.

Actual profile: `likelihood_field_prob`, laser range 20 m, alpha3 0.02,
alpha4 0.001, BT acknowledgement timeout 200 ms. C++ code, source-image TF,
20 ms depth matching, detector and camera settings stayed unchanged. Automated
build/check commands exited zero; the automated result was PASS and overall
acceptance remained INCOMPLETE.

The first run began in a fresh owned warehouse with the normal startup prior
applied once. Search and recording processes restarted for the second run,
which inherited the continuing world and particle filter. These are sequential
repetitions, not independent fresh-PF trials. Scene, physics and RSP readiness
were root-reviewed before movement. No Native pose seeded ROS or a goal.

## Actual short-run results

| Measurement | Trial 1 | Trial 2 |
|---|---:|---:|
| Internal mission | Completed 16/16 | Completed 16/16 |
| Duration wall / simulated seconds | 434.554 / 414.243 | 445.606 / 428.613 |
| Credited image sources | 56 | 57 |
| Maximum credited Native XY error | **0.097425 m** | **0.330539 m — FAIL** |
| Maximum credited Native yaw error | 0.004055 rad | 0.004372 rad |
| Recorded map-home XY / yaw error | 0.063350 m / 0.058151 rad | 0.066313 m / 0.052999 rad |
| Terminal Native displacement from that run's actual start | 0.081857 m | 0.070221 m |
| CameraV5 saved images | 872, all empty | 890, all empty |
| Exact C++ scan-metric containers / scan sources | 168 / 84 | 176 / 88 |
| Independent short qualification | **PASS** | **FAIL** |

All six actual exit receipts were zero for each run. Independent guards checked
capture PID/start tokens absent and no writable canonical SQLite descriptors
before reading either database. Recorders, Native and camera files remained
separate for each trial. All seven controller parameter restorations were
confirmed by actual readback. History closure recorded its real 180-wall-second
collection and original Bash wait exits, with no forced partial status or
synthetic exit receipt.

Every saved PPM's source/header, bytes and SHA-256 was checked. Every credited
image had its exact PPM and independently reconstructed raw image-time TF;
no latest TF or borrowed cross-participant timing assumption was used.
HistoryV2 accepted 324/335 sources, each matching a saved CameraV5 source,
with exact requested image-time TF and depth within 20 ms. These representative
cohorts passed their received-source contracts. Their actual
`all_inputs_available=false`, full-B3 acceptance=false and positive-box witness=false
remain reported. Source-contract success is not positive-person acceptance.

All 84/88 logged local-range scan sources were healthy; minimum local supports
were 78/82. Their full-range diagnostics remained diagnostic-only. The C++
replay reproduced all logged metrics exactly. Healthy residuals and low
reported covariance therefore did not prevent trial 2's position error.

## Trial 2 failure and bounded sensor-objective diagnosis

The failed credits were all at waypoint 2, across its eight viewing headings.
Worst source 971.400 s, heading 2, had signed map-minus-Native error
**(+0.050188, +0.326706) m**. The adjacent actual AMCL mean reported variances
XX 2.56e−5, YY 5.25e−5 and yaw 3.23e−5. The yaw guard passed; position failed.

Three sources were selected by fixed temporal quantiles of the 16 actual view
events: indices **0, 8, 15**. Each used the latest actual AMCL header before
that view's first credited image and its exact raw scan. These AMCL sources
preceded credit by 0.900/1.299/1.098 s and were decelerating; they are not
claimed stationary. The analyst had already inspected the Native failure.
No Native coordinate or error optimized the event indices, scan, grid center,
noise parameter or thresholds.

The same finite grid, centered on actual AMCL means, covered ±0.75 m XY at
0.025 m steps and ±0.15 rad yaw at 0.01 rad steps. Sensor results were sealed
before the following source-specific Native comparison; 34 scalar/grid checks
and five earlier scalar references passed.

| Event / exact AMCL source | LF and LFP sampled peak offset XY/yaw | LFP peak/mean weight | Direct AMCL Native XY | Sampled peak Native XY |
|---|---|---:|---:|---:|
| View 0 / 780.501 s | (0, +0.175 m, 0 rad) | 2.200 | 0.122543 m | 0.074982 m |
| View 8 / 952.602 s | (0, −0.275 m, 0 rad) | 2.939 | 0.324367 m | 0.062364 m |
| View 15 / 1013.802 s | (0, −0.275 m, 0 rad) | 2.880 | 0.310645 m | 0.060785 m |

Reported marginal Y standard deviations were 0.00570/0.00715/0.00811 m.
A Gaussian covariance approximation puts these sampled peaks about
40.6/42.6/34.2 radii from the means. That is not an actual particle-support
measurement: the original nine-topic bags contain **no particle cloud**.
The LF sampled 99% Y envelopes span 0.200/0.275/0.650 m, showing a weak axis;
a quantized finite peak is not a global optimum or calibrated posterior.
Better nearby poses under the current model do not uniquely identify why the
filter remained biased. The original 0.25 m guard remains fixed.

## Processing and additional motion scope

Mission-source camera cohorts contained 828/857 distinct images at approximately
2.000 simulated Hz and 1.924/1.938 wall-arrival Hz. Their image-age median/P95/max
were 0.285/0.318/0.384 and 0.282/0.309/0.411 simulated seconds. Search recorded
629/674 eligible observations at approximately 2.000 simulated Hz, with ages
0.312/0.351/0.423 and 0.306/0.342/0.372 s. Its return-phase observation freeze
means that list is not the full detector-array stream.

A separate trial-1 motion audit paired 11,507 actual odometry-TF sources with
Native. Map-TF XY median/P95/max was 0.074415/0.166114/0.170628 m; maximum yaw
error was 0.022294 rad. These broader robot-pose statistics remain separate
from its 56 credited-image qualification. Fixed-initial-frame odometry drift
was scored only offline; it was not fitted or supplied to localization.

All **1,762** saved camera arrays were empty, with zero boxes and no recorded
drops. There are no positive confidence samples, recognition-range result,
person-localization accuracy or RViz-person-marker proof in these runs.

The next proposed experiment combines LFP scoring with only the course alpha4
value 0.2 to test broader rotation-induced spatial proposals. It is a prospective
hypothesis, not adoption or a Native-coordinate fit. The earlier private
LF+alpha4 diagnostic's failed criterion remains failed. A new source/build,
particle-cloud capture and two actually accepted short runs are required before
further mission validation.

Full measured results, source stamps, seals, readbacks and artifact hashes are
in [the data packet](data/amcl-lfp-repeated-short-validation-20261202.json).
Closed audit commands were
`bash /tmp/cse180-amcl-lfp-mission-01-trial-{01,02}-offline/run-audit-after-closed.sh`;
R2 grid/scoring tools are frozen under
`/tmp/cse180-amcl-lfp-trial02-event-objective-20261202` (sensor seal `462c841c…`).
Raw data and generated grids remain outside Git. Both internal completed
missions and the overall **one-PASS / one-FAIL** qualification are preserved.
