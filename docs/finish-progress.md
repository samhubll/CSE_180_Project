# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Candidate8a1913b4 changes only the likelihood model after a passing bounded stationary comparison. Fresh prescribed build/scoped checks passed217 Search tests and3 detector tests with one existing skip. Full acceptance remains7/34 PASS,27 not passed. [Receipt](amcl-lfp-candidate.md). |
| Perception | Source-time C++ implementation retained. This hour's side-on fixture missed; frontal fixture produced real finite localizations/stableID0 and a visible green RViz marker. Exact numerical/source-flag audit is being finalized; no full-mission claim. |
| Transit, scan, return integration | Candidate55edf217 internally completed16/16 and map-home return in605.656wall seconds, but independent credited-image position error reached0.548607m, above the declared0.25m qualification limit. Camera capture also missed one pre-mission RGB source after its declared warmup and remains partial. The repeat correctly stopped before trial2. Earlier713 successes and northern failure remain historical. Current candidate6b then failed0/16 during bounded localization recovery: source-time bias remained about0.18m while the unchanged scan residual median stayed0.21m. Current localization reliability is unresolved. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | Historical713 **F1 passed** with8-view/home recovery; its credited-image native error reached0.284697m. That diagnostic is retained. Fault groups need current8a1913b4 evidence; earlier source results remain historical. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current74-stop geometry retains3496 nominal misses/3.1464m² and unresolved continuous/3D/recognition scope. The exterior-domain review accounts for10 cells conditionally; it does not change the generic denominator or establish complete coverage. Actual E7 fixture views are pending. The84-stop proposal remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Six-package UNFINISHED checkpoint ZIP verified; separate extracted build passed all6 packages in21m32s atd7a069b7. Final PDF/submission G3 remain pending. |
| Final acceptance | Candidate8a1913b4 automated mode passed, with7/34 gates PASS and27 required checks not passed. Overall acceptance remainsINCOMPLETE; automated-mode exit0 does not certify the required live observations. |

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
likelihood model and passed fresh automated checks; fresh-world qualification
is next. No full-mission acceptance follows from these bounded experiments.
