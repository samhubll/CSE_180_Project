# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Candidatea956b5b7 tests course alpha4=.2 alongside LFP after parent8a failed its second accuracy qualification. Fresh prescribed build/scoped checks passed217 Search tests and3 detector tests with one existing skip. Overall remains7/34 PASS,27 not passed. [Receipt](amcl-lfp-proposal-candidate.md). |
| Perception | Source-time C++ implementation retained. This hour's side-on fixture missed; frontal fixture produced real finite localizations/stableID0 and a visible green RViz marker. Exact numerical/source-flag audit is being finalized; no full-mission claim. |
| Transit, scan, return integration | Currenta956 passed both closed16-view/home short qualifications: credited Native xy maxima0.058115/0.064229m, all captures/source guards/stopped cleanup/actual7restore passed. [Measured record](amcl-lfp-proposal-repeated-short-validation-20261203.md). These sequential shorts prove no positive person, full route or complete coverage; earlier failures remain historical. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | Currenta956 [service cancellation](fault-F7-service-a956-validation-20261203.md) passed its action/stop/capture checks and8-view/home recovery; SIGINT is running, so the fullF7group remains pending. Historical713F1 remains historical; positive epochF6 and other current fault groups are unverified. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current74-stop geometry retains3496 nominal misses/3.1464m² and unresolved continuous/3D/recognition scope. The [gap audit](coverage-gap-audit-20261203.md) conditionally accounts for the nominal cells without changing that denominator. Both Stop38 and the private northwest test missed the northern fixture. Neither the75-stop northwest nor84-stop proposal is adopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Six-package UNFINISHED checkpoint ZIP verified; separate extracted build passed all6 packages in21m32s atd7a069b7. Final PDF/submission G3 remain pending. |
| Final acceptance | Candidatea956b5b7 automated mode passed, with7/34 gates PASS and27 required checks not passed. Overall acceptance remainsINCOMPLETE; automated-mode exit0 does not certify the required live observations. |

The historical **AMCL8 candidate** passed one short mission, following retained failures;
the subsequent tight-stop failure means repeatability is not established.
It changes AMCL's measurement domain and random-likelihood normalization.
The fresh-start comparison does not establish causality or person accuracy.
Person confidence, localization rules, view gates and home tolerances remain
required. See [the observed result](amcl-local-range-live-validation-20261202.md).

The earlier **12–18 hour** estimate is not a reliable countdown. The requestedone-hourcheckpoint is documented in
[the closeout](hour-closeout.md); it is not final project completion. Repeated observed integration failures
have widened the earlier estimates; this is not a countdown.
The controlled faults and full-route results may reveal further work. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the first actual full route. The historical713 short runs took approximately8 minutes
each, including transit and home return; later candidates failed qualification. Extrapolation to74 stops is uncertain:
allow several hours per full mission, followed by scoring and a fresh extracted
workspace build. Fault and E7 checks come first and can reveal required fixes.

The current candidate separately fixes the observed zero-covariance startup
prior and the independently scan-measured yaw odometry scale. The nonzero prior
alone completed a short mission but failed its native accuracy guard; that
adverse result is retained. See the [startup trial](amcl-startup-prior-live-validation.md),
[drive derivation](drive-calibration-review.md), and
[independent live calibration](drive-calibration-live-validation.md).

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.

The bounded [two-Spin diagnostic](amcl-rotation-diagnostic-20261202.md)
completed with all captures closed and actual stopped tails. R8 median improved
from0.21 to0.18m; selected independent AMCL position errors improved from0.169
to0.139m. The stronger sensor mode remained outside actual particle support.
All earlier failed prearms are preserved. A separately declared course-default
alpha4 comparison failed its mean-to-likelihood-peak criterion:0.177m exceeded
0.10m. Particle support and scan residuals improved, but independent position
error worsened from0.135 to0.156m. The original setting was restored. The new
stationary likelihood-scoring comparison passed8/8 sensor checks and its
independent pose guard (0.158→0.038m). Candidate8a1913b4 changes only the
likelihood model and passed fresh automated checks. Both fresh-world short
missions completed16/home, but trial2 failed independent credited-image
accuracy (0.330539m >0.25m); only trial1 qualified. No full-mission acceptance
follows, and all earlier failures remain recorded.

Candidatea956b5b7 changed only alpha4 to the
course default0.2 alongside LFP. New captures add particle clouds. The failed
8a second run and earlier failed alpha4/LF experiment are retained; no gate
is relaxed. Its subsequent two short qualifications passed; no full mission
is certified by the build or those short runs.

Both a956 short runs are now independently qualified. Their sequential/inherited
filter scope is explicit; all1759 saved arrays were empty. The northern
source-collision-eligible female fixture was newly inserted and verified in
Gazebo after closure; the first controlled Stop38 run completed8views/home but its wrapper failed124
from a terminal-recorder race. Northern160credited arrays had0boxes;9later
return detections were default-standing and were fenced from Search.
[Closed evidence](e7-north-stop38-visibility-20261203.md) supports shelf
occlusion rather than range/FOV/depth shortage. The preexisting geometry
proposal northwest point completed its private
[predeclared diagnostic](northwest-viewpoint-protocol-20261203.md): all8headings/
160sources were collected, but the fixture was missed and return failed at
`current_and_image_time_tf`. The default walking track had0.258579m error and
no extras across the three validation truths. Offline confidence0.5/0.3/0.1
each produced0/20heading7candidates from one unique pixel appearance. The
[closed record](e7-nw-validation-20261203.md) retains575raw transport losses,
failed cleanup and unverified home. Production74stops and confidence0.5 remain
unchanged; no E7/coverage pass is claimed.

The impaired old world was subsequently stopped with zero owned survivors,
after verified private-fixture removal. A fresh a956 default world now uses a
separate clock epoch and normal launch prior; its initialization does not repair
the failed old-world restoration. Independent basic faults and the default full
mission can collect their own evidence while coverage remains pending. Both
full missions, positive-input faults, coverage resolution, report and final ZIP
remain required.
