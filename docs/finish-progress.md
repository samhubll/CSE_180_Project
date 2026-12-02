# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Latest position-then-spin build passed: 142 search tests; 3 detector checks, one existing skip; no failures. |
| Perception | Existing source-time depth/TF, robust ROI and confirmation implementation retained. New source-safety capture verified 110 empty sources during turning/stationarity; positive production corroboration is still required. |
| Transit, scan, return integration | Fresh AMCL8 candidate completed16/16; stopped home errors0.070m/0.014rad; cleanup and six restored parameters verified. Camera has three pre-home gaps; all56 credited images retained. Whole-project acceptance remains incomplete. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | **2/7 groups observed passing**: unreachable-goal failure/recovery and both service/SIGINT cancellation/recovery. Clock interruption is running; other groups remain pending. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current 74-stop geometry has documented unresolved regions. An 84-stop proposal is offline only and remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Final archive, separate extraction and current-source six-package build pending. |
| Final acceptance | Every required gate must pass; no completion claimed. |

The **AMCL8 candidate** passed the short mission, following retained failures.
It changes AMCL's measurement domain and random-likelihood normalization.
The fresh-start comparison does not establish causality or person accuracy.
Person confidence, localization rules, view gates and home tolerances remain
required. See [the observed result](amcl-local-range-live-validation-20261202.md).

Working remaining-time estimate: **6–9 hours**, with uncertainty from the
controlled faults and full-route results. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the next short integration and after the first actual full route.

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.
