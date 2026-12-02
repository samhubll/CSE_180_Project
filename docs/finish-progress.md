# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Latest position-then-spin build passed: 142 search tests; 3 detector checks, one existing skip; no failures. |
| Perception | Existing source-time depth/TF, robust ROI and confirmation implementation retained. New source-safety capture verified 110 empty sources during turning/stationarity; positive production corroboration is still required. |
| Transit, scan, return integration | Latest two-stop run failed 8/16 at the tight waypoint after post-spin localized xy changes. Robot stopped; cleanup passed; return unverified. |
| Full default search | **0 completed**; complete route/person scoring/home evidence pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | **0/7 required live scenarios accepted**; prepared fixtures/static checks are not live acceptance. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current 74-stop geometry has documented unresolved regions. An 84-stop proposal is offline only and remains unadopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Final archive, separate extraction and current-source six-package build pending. |
| Final acceptance | Every required gate must pass; no completion claimed. |

The active correction is a separately declared **AMCL 8 m laser-matching
candidate**. Previous replay showed far scene/map disagreement; the latest
strict arrivals also changed localized xy after heading alignment. The next
fresh-world trial will measure whether this candidate improves those outcomes.
It changes the AMCL measurement domain and random-likelihood normalization;
it is not an established accuracy fix. Person confidence, localization rules,
view gates and home tolerances remain required.

Planning estimate: **6–9 hours once the integration is stable**, with additional
debugging uncertainty until a complete transit/scan/home test passes. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the next short integration and after the first actual full route.

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.
