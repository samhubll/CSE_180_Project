# Local-range scan-health candidate

The C++ controller now evaluates laser/map readiness over finite sensor returns
up to `scan_quality_range_m=8.0` m. This is an explicit change to the diagnostic's
input domain, motivated by the [exact-source replay](scan-health-range-review.md).
The same scan timestamp, TF, ray stride and distance field are used for local
and full-range results. Full-range residuals remain logged separately and
cannot supply local support or readiness. Their existing log cadence is five
simulated seconds; retain raw bags to inspect intervening excursions.

The known-hit minimum of 40, median limit 0.20 m, P90 limit 0.50 m, covariance
and freshness checks remain unchanged. Person projection, source-time depth/TF,
confirmation, view gates and independent 0.5 m person scoring remain unchanged.
Neither range domain guarantees absolute localization accuracy.

## Build and checks

Candidate source identity:
`eca1de31229d857e7ee6a51a07cd76660405b264be172704ef4be599ddf1c7a2`.
The [build record](data/local-scan-build-20261202.json) hashes the actual logs,
test XML and driver under `/tmp/cse180-validation/20261202-local-scan-01`.

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 bash scripts/project.sh build
# Then the scoped colcon commands documented in SETUP.md.
```

Build exit 0; scoped test/check exits `0 0 0`. Search reports **140 tests,
zero errors/failures/skips**. Detector reports **three checks, zero
errors/failures and one existing skip**. The range-helper suite includes
finite/boundary/invalid-input checks and a synthetic near/far endpoint example;
synthetic geometry is not live accuracy evidence.

## Fresh live trial

The separate predeclared run is
`/tmp/cse180-validation/20261202-local-scan-live01/run.sh`, with its criteria
in `protocol.json`. It requires both first waypoints, all **16** qualified
views, successful return to the actual recorded home within **0.25 m /0.10 rad**,
stopped motion and cleanup. Real detector outputs, raw scan/TF recording and
independent native robot-pose capture are armed before motion. Four legitimate
no-motion AMCL updates supply no pose and are recorded before starting.

The run failed after **13/16 views**, with `action_navigate_aborted` during a
tight-pose correction; home return remained unverified. It stopped with all
cleanup flags true. All 64 logged local/full scan pairs replay exactly, with
local support 69–131 and no scan-health recoveries. All three independent
source cohorts retained their original B3 failures. See the
[complete live record](local-scan-live-validation-20261202.md). This does not
select a final profile or establish person accuracy, full-route support or
coverage. A separate position-then-spin change requires new live validation.
