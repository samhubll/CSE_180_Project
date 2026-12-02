# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Current d7a069b7 source built and passed184 search checks and3 detector checks, no failures/errors and one existing detector skip. |
| Perception | Source-time C++ implementation retained. This hour's side-on fixture missed; frontal fixture produced real finite localizations/stableID0 and a visible green RViz marker. Exact numerical/source-flag audit is being finalized; no full-mission claim. |
| Transit, scan, return integration | The hour's single measured12m AMCL-domain candidate failed0/16 on bounded localization recovery after100.802wall seconds. All recorders/restorations/stopping passed; no second trial. Localization remains the active blocker; no final profile adopted. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | **3/7 groups observed passing across recorded source versions**: unreachable goal, service/SIGINT cancellation, and the repeated clock interruption with8-view/home recovery. Earlier clock-pause recovery failed and is retained. Final-source corroboration and other groups remain pending. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current 74-stop geometry has documented unresolved regions. An 84-stop proposal is offline only and remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Six-package UNFINISHED checkpoint ZIP verified; separate extracted build passed all6 packages in21m32s atd7a069b7. Final PDF/submission G3 remain pending. |
| Final acceptance | Current automated checks PASS; strictfull audit remainsINCOMPLETE:8/34PASS,26requirednotpassed,exit1. ActualG4display/motiondemonstration observed; no fullmissioncertification. |

The **AMCL8 candidate** passed one short mission, following retained failures;
the subsequent tight-stop failure means repeatability is not established.
It changes AMCL's measurement domain and random-likelihood normalization.
The fresh-start comparison does not establish causality or person accuracy.
Person confidence, localization rules, view gates and home tolerances remain
required. See [the observed result](amcl-local-range-live-validation-20261202.md).

The earlier **12–18 hour** estimate is no longer reliable while localization
blocks short integration. The requestedone-hourcheckpoint is documented in
[the closeout](hour-closeout.md); it is not final project completion. Repeated observed integration failures
have widened the earlier estimates; this is not a countdown.
The controlled faults and full-route results may reveal further work. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the next short integration and after the first actual full route.

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.
