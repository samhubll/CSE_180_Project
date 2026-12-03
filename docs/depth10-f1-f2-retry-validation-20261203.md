# Depth10 F1/F2 retry validation — December 3, 2026

Both current-source **fault-and-recovery checks passed** in the closed V5 retry: batch exit 0, owner exit 0, zero surviving owned processes. Expected fault missions failed, stopped and then recovered normally. The [original batch record](depth10-basic-faults-validation-20261203.md) remains unchanged: original batch 1, incomplete F1 and unperformed original F2 are not repaired or relabeled by this later run.

Production remains `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82` with depth 0.3–10 m and confidence 0.5. Helper revision `c705f52` fixes process-retirement bookkeeping; compiled Search is unchanged. Both cases use existing route index 4 and normal one-stop/eight-view recovery. The continuing warehouse launch retains parent `a956b5b7…`; actual source-bound AMCL LFP20/alpha4=0.2, BT200ms and controller profiles passed. All simulation-facing nodes used simulated time; movement stayed in Gazebo. Known person positions were used only by offline scoring.

## Actual fault and recovery results

| Measurement | F1 unreachable goal | F2 detector loss |
|---|---:|---:|
| Main status/reason | failed /`action_navigate_aborted` | failed /`live_rgb_depth_calibration_detector` |
| Main wall seconds / completed views |17.004009857 /0 of8 |15.904789717 /0 of8 |
| Selected observed Navigate terminal |ABORTED |SUCCEEDED before detector loss |
| Recomputed fresh zero-odom span, sim seconds |14.940 |18.828 |
| Normal recovery wall seconds / views |93.555861810 /8 of8 |92.503746810 /8 of8 |
| Recorded-home XY/yaw error, m/rad |.003088327/.000116914 |.003783399/.031570407 |
| History retirement wait, wall seconds |.236802191 |.301308731 |
| Actual history child exit |1 |1 |

F1 recorded two accepted Navigate results, both ABORTED, with zero falsely completed views. F2's selected Navigate had already succeeded before the detector-loss challenge; the fault result is not a claim of canceling an active Navigate there. Both primary read-only C++ observers passed independent raw-JSON corroboration of the selected UUID's EXECUTING-to-declared-terminal transition, fresh continuous>=3sim stopped odometry, finite zero commands, clock progression and no surviving observed active goals.

Both main/recovery pairs passed actual seven-value controller readback and complete NativeV2/CameraV5/finalized 14-topic recording checks. Every recovery completed 8/8 views, returned to its recorded starting pose, stopped and reaped its worker. Before evidence reads, both global owner/session tokens and all 16 core case PID/start receipts were retired; 652 selected source inodes had **zero writable descriptors**. No SQL, bag conversion or canonical-file writes were used by the independent audit. Recording completeness is not an independent warehouse-wide Native accuracy result.

## Detector source-time loss and restoration

The actual F2 witness recorded:

```text
last RGB source       19276701000000 ns
last depth source     19276701000000 ns
last processed source 19268901000000 ns
```

RGB and depth continued **7.8 sim seconds** beyond the last processed detector source, exceeding the predeclared 4 sim minimum. This is a difference between observed source-image headers, not wall-time loss duration or an invented receive stamp. Actual STOP and CONT verification events were recorded; the same persistent detector PID/start token was restored to state **R**. The loss mission completed **zero views**. The raw observer's source identity, simulated-clock progression/no-rewind and stop checks passed separately.

The interrupted source-history flags remain unchanged: `collection_completed=false`, `interrupted=true`, `pass=false`, `all_inputs_available=false`, `production_no_fake_points_verified=false` and `b3_acceptance_gate_pass_claimed=false`. F2's A4 contract flag is false during the injected detector loss. Secondary zero-only observers remain UNVERIFIED/passfalse and do not replace primary selected-action evidence. These records do not establish positive-person stale-input localization or whole-run B3 acceptance.

## Bounded retirement fix, with original failure preserved

V5 rechecks PID presence after failed/empty state queries: a vanished child retires; a still-present child with unknown state keeps the bounded wait. Z/X retire and R/S remain alive. The original **8-second bound remains unchanged**. History wait monotonic intervals were 149016.178606843→149016.415409034 and 149219.216862528→149219.518171259, respectively. Exit 1 from the intentionally interrupted History collector was recorded and reaped; its false/partial outcome was not promoted to a passing source-history result.

The [offline regression](validation-tools/test-process-retirement.bash) passed **11 mocked checks, exit 0**, without real process queries, signals, ROS or simulator calls. Earlier V3/V4 proposals were unrun. The original short-timeout failure remains a source/timing-supported retirement-race diagnosis whose exact runtime interleaving was not recorded; this successful retry does not rewrite that evidence. Separate postretry-health observations were not read by this unit.

## Closed recovery-person diagnostics

| Recovery | Standing-person distinct images / XY validation error | Unvisited default walking person | Extra/invalid confirmed tracks | Full default scorer exit |
|---|---:|---|---:|---:|
| F1 |16 /.247431761m |miss |0/0 |1 |
| F2 |31 /.253198740m |miss |0/0 |1 |

The independent C++ scorer read closed recovery mission/scenario JSON only. [The data record](data/depth10-f1-f2-retry-validation-20261203.json) retains every match, miss and extra. A smoke recovery is not a full default-world search, so exit 1/pass false and the walking-person misses remain correct. No expected person count was passed to production, and this diagnostic does not replay source RGB/depth/TF or measure new detector range.

## Commands and frozen bindings

The actual global owner was `/tmp/cse180-validation/20261203-depth10-unreachable-detector-retry-01-driver-owner`; its recorded command was `bash /tmp/cse180-depth10-after-basic-failure-review-20261203/run-v5-retry.sh`. The launcher, command receipt, source protocol and hashes are retained in the data record. Its actual case API calls were:

```bash
# Recorded invocations; existing closed outputs are immutable, not rerun targets.
bash /tmp/cse180-depth10-unreachable-detector-retry-v5-20261203/run-one.sh F1 4 F1-retry-01
bash /tmp/cse180-depth10-unreachable-detector-retry-v5-20261203/run-one.sh F2 4 F2-01
# Actual CLOSED audit, exit 0; use a new output directory for another audit.
ruby /tmp/cse180-depth10-v5-retry-closed-audit-20261203/audit.rb \
  /tmp/cse180-depth10-after-basic-failure-review-20261203/root-closed-v5-retry-review.json \
  /tmp/cse180-depth10-v5-retry-closed-review-20261203 --with-person-scores
```

| Frozen artifact | SHA256 |
|---|---|
| V5 harness manifest |`8e6cf918943030dd30367dc67ca3385a21cc55cfa59b8d1bd3c9b3634e87706a` |
| V5 root protocol |`3d68c7217b03b25fadfaa7408067fdf4b24e31a82d758e146c06855e53ca9f0f` |
| Audit preparation |`be6d28f851097820870fe6de2ca0dfeda4dece2828298bbfbace626a147fbbbf` |
| Closed pair final-review-manifest.json,122pins |`6057a1c36c53a3907f143dfbacb127784fe3bec56b7f8cf051fcf56a89bfd689` |

F3/F4, positive-epoch F6, E7, full 74-stop/592-view missions, complete coverage and final acceptance remain outside this two-case record. No acceptance JSON, tracker, roadmap, Git, live runtime or build action was performed by this evidence unit.
