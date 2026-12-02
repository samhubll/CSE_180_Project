# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Latest braking candidate build passed: 143 search tests; 3 detector checks, one existing skip; no failures. A focused goal-stability plugin is now being implemented and needs a fresh build. |
| Perception | Existing source-time depth/TF, robust ROI and confirmation implementation retained. New source-safety capture verified 110 empty sources during turning/stationarity; positive production corroboration is still required. |
| Transit, scan, return integration | AMCL8 previously completed16/16; later trials failed11/16 and8/16. Lower Spin minimum speed reduced observed stopping rotation, but its trial still failed8/16 after transient position success followed by a map correction. A continuous pose/stopped dwell check is being implemented. Each failed first repetition halted the declared second trial. Whole-project acceptance remains incomplete. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | **3/7 groups observed passing across recorded source versions**: unreachable goal, service/SIGINT cancellation, and the repeated clock interruption with8-view/home recovery. Earlier clock-pause recovery failed and is retained. Final-source corroboration and other groups remain pending. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current 74-stop geometry has documented unresolved regions. An 84-stop proposal is offline only and remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Final archive, separate extraction and current-source six-package build pending. |
| Final acceptance | Every required gate must pass; no completion claimed. |

The **AMCL8 candidate** passed one short mission, following retained failures;
the subsequent tight-stop failure means repeatability is not established.
It changes AMCL's measurement domain and random-likelihood normalization.
The fresh-start comparison does not establish causality or person accuracy.
Person confidence, localization rules, view gates and home tolerances remain
required. See [the observed result](amcl-local-range-live-validation-20261202.md).

Working remaining-time estimate: **8–12 hours**, with low confidence until
the short integration route passes. Repeated observed integration failures
have widened the earlier6–9hour estimate; this is not a countdown.
The controlled faults and full-route results may reveal further work. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the next short integration and after the first actual full route.

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.
