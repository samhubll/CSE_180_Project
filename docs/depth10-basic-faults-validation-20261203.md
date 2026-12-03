# Depth10 fault validation — closed original batch, December 3

The first four fault/recovery cases passed independent checks. **The original six-case batch failed:** batch exit 1, owner exit 1, zero surviving owned processes. F1 reached the intended Search failure but its recording orchestration ended early; F2 was never started. The later V5 retry was active/pending when this record was written, and its files were not inspected. This record does not claim all-six or project acceptance.

Source remains `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`, with Search depth 0.3–10 m and confidence 0.5. The continuing world was launched under parent `a956b5b7…`; Nav2/localization/robot description were unchanged. The actual preregistered protocol uses retained route index 4, rather than the older prospective index 0 plan. Movement was confined to Gazebo with simulated time. Known person positions were used only by offline validation, never as fault-navigation targets or production count targets.

## Four passing cases, with their normal recovery

| Case | Actual fault result | Fault wall seconds / views | Selected Navigate terminal / fresh stopped sim seconds | Recovery wall seconds / views | Recorded-home XY/yaw error, m/rad |
|---|---|---:|---|---:|---:|
| F7 service | cancelled, `cancel_service` | 14.555114 /0 of8 | CANCELED /16.812 | 290.506150 /8 of8 | .076416291/.006369953 |
| F7 SIGINT | cancelled, `SIGINT_or_SIGTERM` | 13.205991 /0 of8 | CANCELED /14.544 | 330.156606 /8 of8 | .089192670/.050493371 |
| F5 clock pause | failed, `simulation_clock_stalled` | 16.605736 /0 of8 | CANCELED /17.208 | 317.456005 /8 of8 | .079474225/.057350618 |
| F6 covariance | failed, extreme planar variance | 146.704758 /1 of8 | SUCCEEDED before covariance rejection /15.300 | 92.807040 /8 of8 | .007731677/.053292398 |

For each case, the unchanged strict current-source case guard and a closed replay of the exact currentv2 assessment body passed. Raw observer JSON independently corroborated the selected UUID's EXECUTING-to-declared-terminal transition, at least 3 sim seconds of fresh stopped odometry, finite zero commands near terminal, clock progression and no surviving observed active goals. The covariance case's selected Navigate had already succeeded; this is not a claim that an active action was canceled there.

Both fault and recovery scopes passed actual seven-value controller readback, complete NativeV2/CameraV5 recording and finalized nonempty 14-topic raw metadata. Every normal recovery completed 8/8 views, returned to its recorded home, stopped and reaped its worker. All eight core PID/start receipts per passing case were retired. These are bounded fault/recovery results, not a full 74-stop search or an independent Native accuracy score for the entire warehouse.

Before any evidence audit, the whole owner/session tokens and 36 available core case tokens were retired; 2784 selected source inodes had **zero writable descriptors**. The missing four core tokens belong to F1's unreached recovery. No SQLite, bag conversion or raw image/depth replay was used. Original canonical evidence was never rewritten. The audit exits 1 because the full batch remains incomplete; its separate `BASIC4_subset_pass=true` is scoped to the first four cases only.

## Covariance timing: one valid earlier image cohort

The35-message covariance fixture's first injected source was `18172791000000`. Four credited images were `18170901000000`, `18171402000000`, `18171900000000` and`18172401000000`: all at least**0.390 sim seconds before** that first injected source.

View completion at `18172842000000` was **0.051 sim seconds after** the first injected source. The first recorded extreme-covariance rejection used header source `18172812000000` and arrived at `18173139000000`, **0.297 sim seconds after completion**. No view completed after that actual observed rejection. Thus the source-image cohort preceded injection; the completion event itself must not be described as strictly before injection. Source stamping, publication and callback arrival are distinct. F6 covariance is **not positive-epoch F6**.

## F1: intended Search failure, incomplete independent evidence

Search received two accepted Navigate results, both ABORTED, and failed in **15.153043528 wall seconds**, with 0/8 views and reported stopped/cleanup true. The primary observer saw its selected UUID transition from EXECUTING to ABORTED, but recorded only **1.404 sim seconds** of continuous zero odometry and remained **UNVERIFIED/passfalse**. Normal `mission.exit`, independent controller readback and recovery were never reached. Internal cleanup flags do not replace the missing independent seven-value receipt.

HistoryV2 retains SIGTERM 15, 15.470271922 wall seconds, `interrupted=true`, `collection_completed=false`, `pass=false`; `source-history.exit` contains `unverified_timeout`. File metadata places terminal observation at 10:57:15.402334UTC, completed history JSON at15.561004UTC and the timeout indication at15.887214UTC—about **0.485 wall seconds** after terminal-observation metadata, with the 60 KB history JSON already written. These facts do not establish an actual eight-second collector shutdown overrun or a CPU/serialization cause.

The frozen v2 `alive()` predicate could treat failed/empty process-state output as alive (`empty != Z`), allowing a retirement-query race to produce a premature timeout indication. The source and timing support this diagnosis; **the exact runtime interleaving was not recorded**. Under `set-e`, that timeout branch entered abort cleanup before the normal readback/zero-guard/recovery sequence. The original failure remains immutable; later stopped/parameter observations can establish retry readiness, not repair this case.

The separate helper fix conservatively rechecks PID presence after failed/empty state queries: a disappeared PID is retired; a still-present PID keeps the bounded wait. Z/X are retired and R/S remain alive. The original 8-second deadline is preserved. V3's proposed longer wait and V4's earlier query-failure policy were never run. Only documentation/validation helpers changed; the production source identity remains 9df.

[The offline regression](validation-tools/test-process-retirement.bash) extracts only the actual `alive()` function and mocks both kill and Ruby—no complete runner sourcing, real process queries, signals or ROS calls. **11 pure checks passed, exit 0**; the historical predicate bug is reproduced separately. The earlier 9-check proposal log and source provenance are retained as a superseded proposal. Actual tested function SHA256: `65c4172a55f3aa7c4884d1450a6ff641faa1a3d56281ff54f54a2fc119853378`; current regression-file SHA256: `3bf83ff543330b884ab0dc64303dbc00db4b46baf1440779f9ec236532d4895f`.

## Closed recovery-person diagnostics

| Recovery | Standing-person distinct images / XY validation error | Other default truth | Extra/invalid confirmed tracks | Full default scorer exit |
|---|---:|---|---:|---:|
| F7 service |43 /.192415502m | walking person missed |0/0 |1 |
| F7 SIGINT |51 /.227375718m | walking person missed |0/0 |1 |
| F5 |50 /.230678838m | walking person missed |0/0 |1 |
| F6 covariance |16 /.258854205m | walking person missed |0/0 |1 |

These actual C++ diagnostics read closed recovery mission JSON only and retain every match, miss and extra in [the data record](data/depth10-basic-faults-validation-20261203.json). A smoke recovery is not a full default-world search, so the full scorer's exit 1/pass false remains correct. This does not rerun source RGB/depth/TF admission checks or claim a new range measurement.

## Commands and frozen evidence

Actual closed diagnostic command (existing output is immutable; use a new directory for another audit):

```bash
ruby /tmp/cse180-depth10-current-basic-closed-audit-20261203/audit.rb \
  /tmp/cse180-depth10-after-basic-failure-review-20261203/root-closed-batch-diagnostic-review.json \
  /tmp/cse180-depth10-current-basic-batch01-closed-review-20261203 \
  --with-person-scores
# Actual audit exit1; firstfour subset passes, original sixcasebatch does not.
bash docs/validation-tools/test-process-retirement.bash
# Actual 11 mocked checks, exit 0; no motion or process-control call.
```

| Frozen manifest | SHA256 |
|---|---|
| `/tmp/cse180-depth10-current-basic-closed-audit-20261203/manifest.json` | `0a7589fbe042630e50ce0fd7ba3237f4f6235cd4280014c07b2600676ae75c3d` |
| `/tmp/cse180-depth10-current-basic-batch01-closed-review-20261203/final-review-manifest.json` (223pins) | `e50ff4f2befc4da02a040f49fb94056700aee68267710259b2d515c1026a0a79` |
| `/tmp/cse180-depth10-basic-batch01-f1-shutdown-review-20261203/final-review-manifest.json` (36pins) | `4cd19a9f096cc660b0e92fe0f3c7d025e9c485733c15fa4ad54e4336a75d4874` |

Original interrupted source-history and secondary zero-only observer false/UNVERIFIED flags remain unchanged, including their absent full B3 claims. F3/F4, positive-epoch F6, the new F1/F2 retry outcomes, E7, full missions, complete warehouse coverage and final acceptance remain outside this record. No acceptance JSON, tracker or roadmap was updated by this evidence unit.
