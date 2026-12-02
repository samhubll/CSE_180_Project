# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Current source7132444e built and passed216 search checks and3 detector checks, no failures/errors and one existing detector skip. |
| Perception | Source-time C++ implementation retained. This hour's side-on fixture missed; frontal fixture produced real finite localizations/stableID0 and a visible green RViz marker. Exact numerical/source-flag audit is being finalized; no full-mission claim. |
| Transit, scan, return integration | Source7132444e completed two consecutive16-view missions and recorded-home returns in484.555/453.207wall seconds. Independent credited-image map/native errors peaked at0.186283/0.176182m, within the predeclared0.25m guard; both restored all7 parameters and stopped. These short runs do not establish full-route accuracy. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | Current713 **F1 passed**: two actual unreachable-goal aborts, explicit failed0/8 result, independently stopped cleanup, then8-view/home recovery and actual7-parameter restoration. Recovery credited-image native error reached0.284697m; this is retained as a pose diagnostic. Other final-source fault groups remain pending; earlier source cancellation/clock results remain historical. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current74-stop geometry retains3496 nominal misses/3.1464m² and unresolved continuous/3D/recognition scope. The exterior-domain review accounts for10 cells conditionally; it does not change the generic denominator or establish complete coverage. Actual E7 fixture views are pending. The84-stop proposal remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Six-package UNFINISHED checkpoint ZIP verified; separate extracted build passed all6 packages in21m32s atd7a069b7. Final PDF/submission G3 remain pending. |
| Final acceptance | Final acceptance remainsINCOMPLETE. The last strict audit was8/34PASS at earlier sourced7a069b7; that result is stale for7132444e. Source713 scoped checks passed, but the complete final-source runtime matrix has not been rerun. |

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
after the first actual full route. Two short runs now take approximately8 minutes
each, including transit and home return. Extrapolation to74 stops is uncertain:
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
