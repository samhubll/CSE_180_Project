# Tight-goal navigation retry candidate

Source `55edf2177e9f10bccf0ea700bde423ba3507473a791e6a9cb1cea7f0bbac8501`
built successfully and passed 217 Search checks and three detector checks
(zero failures; one existing detector skip). Automated mode exited0; overall
acceptance remains incomplete, with27/34 required checks not passed. Fresh
live qualification and full missions are pending.

The [failed northern trial](e7-north-travel-failure-20261202.md) supplies two
separate observations. Its first Navigate never reached the0.05m outer gate.
The second had4.068sim seconds of recorded stopped poses at0.032663–0.037688m,
inside the mission gate but outside Nav2's0.02m inner goal. Its final abort
separately followed a planner goal-acknowledgement timeout. These observations
do not establish that one change would have completed that run.

First Navigate keeps `min(0.10, 0.4 * waypoint_tolerance)`. Only a failed
Navigate enables a bounded retry at `min(0.10, 0.8 * waypoint_tolerance)`:
0.04m for a tight0.05m waypoint. A dedicated flag resets on Navigate success;
Spin failures and localization-recovery attempt counts do not enable it.
The existing action budget is unchanged, and actual successful action results
remain necessary. All seven temporary Nav2 fields are still restored.

The view/home gates, image-time poses, stationary settling/dwell and source
images remain unchanged. The earlier measured late radial drift remains a
risk after the wider retry. A new C++ regression checks the observed stopped
window against the policy and verifies that subsequent out-of-gate drift
erases image credit. The original conservative first-approach drift regression
is retained. This is policy evidence, not a simulated controller success.

The existing BT acknowledgement parameter changes20→200ms. Installed Nav2
1.3.12 uses simulated time between BT ticks for that budget, with bounded
wall-time executor spin slices. It is not a200wall-ms execution deadline.
Search's clock watchdog and240/45wall-second action limits remain unchanged.
The recorded warning does not prove CPU overload or a missing planner; actual
acknowledgement latency was not measured. A fresh world/reconfiguration is
required because the BT caches this value.

Reproduce the observed build with `bash scripts/acceptance.sh --automated`.
[The candidate receipt](data/navigation-retry-candidate-20261202.json) pins its
six source snapshots and actual build/check outputs. The live retry, strict
source-image credit, home return, fault handling, person accuracy and full
coverage still require current-source observations.
