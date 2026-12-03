# Full-mission startup attempt 01 failure — December 3, 2026

**The v15 capture attempt failed during startup, before any mission Navigate or Spin action began.** Root/tool, root-exit receipt, run driver and outside owner all recorded exit **12**, with zero surviving owned processes. Search reported **cancelled**, `SIGINT_or_SIGTERM`, at **0/592 views**, with no recorded home or return-home action. This is failed startup evidence, not a full mission or a passing cancellation test.

Production source remained `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`. The capture helper's own startup guard timed out and triggered its cleanup. Root did **not** request cancellation; `driver_interrupted` is null. No production or capture source was edited by this review.

## Verified log-path defect

The aggregate reason is `Timeout: actual current Search depth10 startup configuration`. The frozen v15 capture helper has two checks for `usable depth=0.3..10.0m`:

- Startup check, lines 574–576: reads `owners/mission/launch.log`.
- Final check, lines 738–739: reads the same owner log.

[run-mission.sh](../scripts/run-mission.sh), line 91, redirects Search's stdout/stderr to **`mission.json.mission.log`**. The owner log contains the wrapper's result/log/source announcements and a shutdown message; it does not contain the required startup string. The actual Search log does contain:

```text
Perception ready ... usable depth=0.3..10.0m
```

Thus the helper inspected the wrong file. Its false startup-verification flag does not show that Search was configured with the wrong depth cap. The review establishes the path mismatch and the actual startup witness; it does not claim the witness was available before a particular deadline. The helper's exception handler records the timeout, then sends TERM to its owned mission. That explains the recorded cancellation without a user cancellation request.

The Search result reports **6.307188272 wall seconds**, no actions and no `action_started` events. `home_recorded=false`, mission start timestamp is unset at 0, and reported simulated duration is 0. All 592 requested views remain missed. No movement, person-localization accuracy or warehouse coverage result is inferred from this attempt.

## Actual exits and partial flags

| Component | Actual exit / retained result |
|---|---|
| Root tool / root receipt / driver / outside owner | 12 / 12 / 12 / 12 |
| Mission owner | 143; cancelled, no home |
| Native recorder | 1; pass false, collection incomplete, invalid/stale mission interval |
| Camera recorder | 1; recording-only pass false, zero captured images |
| History cohort | 1; pass false, incomplete and interrupted by signal 15 |
| Bag recorder | 0; aggregate bag acceptance remains false |
| Postterminal stopped-odom collector | 0; original pass true, 223 samples over 10.002108572 wall seconds |

Native recorded 4,465 samples but did not establish mission-interval coverage. Its `interrupted=false` flag remains unchanged. Camera's `collection_completed=true` and `interrupted=false` remain alongside `recording_only_pass=false` and `complete_without_captured_images`; those flags are not converted into a passing recording.

History planned 1,800 wall seconds but collected 113.815091581 before the supervisor's partial shutdown. Its original A4 flag is true, while collection/pass/motion-contract/whole-B3 acceptance flags remain false. `all_inputs_available=false` and `production_no_fake_points_verified=false` remain explicit. Its recorded reason, `mission_terminal_cancelled_intentional_partial`, describes the supervisor's cleanup, not a cancellation requested by root.

The original aggregate seven-value readback check is **false**: no original runtime snapshot was available, and `parameter-restoration-check.json` was absent. Search's own cleanup booleans were true, but aggregate owned-cleanup acceptance remains false because a recorder exited nonzero. Later health checks do not repair these original flags. The stopped sidecar spans 8.1 simulated seconds after termination; it does not make the startup or full mission successful.

## Unexpected UTC progression

The two progress entries record:

| Progress UTC | Monotonic elapsed seconds | Completed views |
|---|---:|---:|
| 2026-12-03 13:19:49 UTC | 0.008814147004159167 | 0/592 |
| 2026-12-03 19:38:40 UTC | 66.40783552400535 | 0/592 |

Recorded UTC advanced **22,731 seconds** while the monotonic interval advanced **66.39902137700119 seconds**. The cause is **unproved**. No host-sleep, suspension or clock-service explanation is asserted. This anomaly is retained separately and is unnecessary to establish the source/log-path defect.

## Closed evidence and next step

Before reading the recorded evidence, the independent guard verified exact owner/session/job/discovered-child PID-start retirement, all six job receipt matches and zero outer survivors. **111 selected inodes had zero writable descriptors** and no inspection errors. The after-review check also passed. No SQL, bag conversion, active postattempt-health data or future-attempt data was read. This is a source/log/metadata failure packet, not the formal full-run raw audit.

[The data record](data/depth10-full-startup-failure-20261203.json) preserves all aggregate checks/errors, original collector flags, exact commands, exit receipts and source/log hashes. The frozen review manifest is:

```text
/tmp/cse180-depth10-full-startup-attempt01-closed-review-20261203/final-review-manifest.json
SHA256 f84931935e4f0d1e17be41742ae12fdd14168a5729789bc8f80def654fc673b5
```

The next capture requires a separately reviewed helper correction for both log checks and a new output directory. This failed attempt remains immutable. No acceptance PASS, production fix, successful full mission or final completion is claimed here.
