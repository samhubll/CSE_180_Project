# Temporary obstacle and scenario cleanup validation — December 3, 2026

**E5 passed independent checks for bounded failure, removal and normal recovery. The scoped F8 cleanup checks also passed.** The obstacle run itself failed at 2/16 views and did not return home; that failure remains unchanged. After removal of the owned obstacle, a separate normal run completed 16/16 views and returned home. This establishes the predeclared bounded-failure branch, not obstacle-avoidance success or a full warehouse search.

Both runs used current source `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`, the existing first two route points, simulated time, confidence 0.5 and depth 0.3–10 m. C++ perception, 20 ms matching of depth to source images, image-time TF and scan-health thresholds stayed unchanged. All movement was confined to Gazebo; known person/obstacle poses were offline validation inputs. The continuing world's historical parent identity remained labeled separately.

## Main failure, onset and restoration

The fixed 0.4 × 6 × 1 m barrier, ID 231, was inserted at (2.3, −15.8, .5), yaw 0 through the owned helper. The watcher observed an accepted first Navigate action that succeeded, followed by settling at the first heading with zero credited views. Its owner exited 0. The main owner/driver exited 1, with no surviving owned processes.

| Main measurement | Actual result |
|---|---|
| Status / reason | failed / `localization_recovery_wall_timeout` |
| Duration / views | 276.252453507 wall seconds / 2 of 16 |
| Return-home action | Not performed / unverified |
| Localization recovery | 30.049809911 wall seconds, 10 recorded no-motion requests |
| First bad scan, source time | 24726402000000 ns |
| Last completed view / credited image | 24720084000000 / 24719400000000 ns |
| Actual seven-value readback | All seven restored |
| Postterminal stopped capture | 240 samples, 10.004379514 wall / 8.604 sim seconds, all twist components 0 |

Both views and all six credited images precede the first unhealthy scan. No after-loss view credit, false completion or return-home success was recorded. The bounded recovery failed explicitly after its fixed wall budget. The ten no-motion requests are not a claim of ten distinct successful particle-filter updates.

Insertion timing is preserved precisely: the zero-view trigger observation differs from physical creation. The before/after Native placement snapshots bracket 24724737000000 → 24734316000000 ns; both views precede the before snapshot, and the first bad scan lies inside that bracket. No exact creation timestamp or barrier presence before those views is invented.

A closed raw replay corroborated all 103 logged scan-quality containers at 55 actual sources with zero mismatches. The last pre-loss P90 for the 8 m range was .0299999993 m; first-loss P90 was 2.909999935 m and final P90 was 2.922426342 m, with median 0 and adequate support. The unchanged readiness bound is .5 m P90. For validation only, physical endpoints paired with Native poses had 0 pre-loss versus 128 first-loss endpoints within 3 cm of the fixed barrier surface. This is geometric association, not exact collider identity. After verification, the base reference point remained at least 1.432307 m from the box; that is not a robot collision-clearance measurement.

Root removed only the owned barrier, exit 0, with Native absence verification. The postremoval review verified that all 25 fixed includes, their poses and the normal physics settings were unchanged. It also verified that the original default person IDs were preserved and no owned validation fixtures remained. The closed health probe had all six A4 metrics true and seven defaults restored; its original overall environment flag/exit remained **false/1**, not relabeled. The normal mission subsequently performed its own readiness checks.

## Separate normal recovery 02

Recovery 01's prelaunch refusal is retained as root-reported: its process-text guard matched a parent command, and Search/motion did not start. This report does not claim an independent review of that refusal's runtime receipts. Recovery 02 is the independently reviewed execution:

| Recovery 02 measurement | Actual result |
|---|---|
| Status / views / all job exits | Completed / 16 of 16 / all 0 |
| Duration | 413.557236782 wall / 337.278 sim seconds |
| Recorded-home XY/yaw error | .028916034675 m / .038898632060 rad |
| Credited Native pose checks | 57 images; maximum XY .064443513 m, maximum yaw .004146468 rad |
| Logged versus raw image-time TF | 114/114 base/optical comparisons matched |
| Saved source images | 703 empty / 0 positive; exact RGB/NN joins verified |
| Postterminal stopped capture | 231 samples, 10.002056166 wall / 8.280 sim seconds, all twist components 0 |
| Actual controller restoration | All seven matched original runtime snapshot |

All 17 applicable checks passed for execution, source inputs, stopped motion, restoration and the absence of extra tracks. Every credited source had raw RGB/array/depth agreement within 20 ms, finite source-time geometry and the declared stationary pose/dwell gates. All 57 Native source checks stayed within the predeclared .25 m / .10 rad bounds. Both main and recovery NativeV2/CameraV5 recordings completed, and finalized bags contained all 14 required topics. The main run saved 464 empty images; no positive-person result is claimed for either run.

The original combined 20-check execution/person gate remains **false** for three unobserved person/confirmation/marker checks. The C++ scorer for the full default scenario retains **exit 1**, both default-person misses and zero extras/invalid estimates. This short recovery is not a complete default-person search. HistoryV2's pass, A4 and source-motion flags were true. Its `all_inputs_available=false` and `production_no_fake_points_verified=false` values, and the false whole-B3 acceptance flag, remain unchanged. Two raw-transport loss reports remain recorded; source joins do not prove loss-free delivery to Search.

Before reading raw data, all saved PID/start tokens for owned processes had retired and selected-file descriptor checks found no writable evidence: 609 main/watcher/onset inodes and 835 recovery inodes. FILE-zstd conversion occurred only afterward into new offline directories. Main's derivative deliberately selected scan/pose topics; recovery's converter retained all topics for source/depth replay. The final conversion, scan-replay and recovery-analysis commands exited 0; an initial private stop-field extraction error remains preserved separately. Original canonical recordings were unchanged.

## F8: cleanup after the scenarios

F8 requires restored fixtures and no leftover motion publisher or active test goal. Successful repeats alone do not establish that. The separate read-only C++ observer actually closed with owner requested/final exit 0 and zero survivors; its output passed independent checks of 12 inodes with no writable descriptors and exact PID/start tokens.

Raw recomputation passed all eight selected-action/stop checks, including **133.776 simulated seconds** of fresh continuous zero odometry, zero late commands and no invalid, nonzero or gapped stopped samples. Return Navigate UUID `1aa73ea19ab6d6a49c1402ae6ae92636` was observed EXECUTING → SUCCEEDED. The subsequent home-yaw Spin UUID `62f4a250d6b092f475dde212b47c1012` was also observed EXECUTING → SUCCEEDED. Mission events independently place these actions in returning home and final alignment.

Both action channels had two actual callbacks. The latest observed Navigate array contained three SUCCEEDED goals; the latest Spin array contained one SUCCEEDED goal. No observed executing goal lacked a terminal result, and neither latest array listed ACCEPTED, EXECUTING or CANCELING goals. Status arrays have no source header: their observer receipt times are retained, not invented acquisition times or periodic postterminal callbacks.

The final observer graph and a separate actual CLI snapshot showed exactly two `/cmd_vel` publishers: normal Nav2 `collision_monitor` and `docking_server`, with no test/Search motion publisher. Together with retired owned workers, fixture restoration and the completed, stopped recovery, these support the scoped F8 check. The old continuing world was then retired: warehouse exit 130, detector exit 1 and zero warehouse survivors; those nonzero shutdown codes remain explicit. F8 here covers cleanup **before that retirement**. The subsequently launched fresh world was not inspected by this review.

## Reproduction and sealed evidence

[The data record](data/depth10-temporary-obstacle-validation-20261203.json) retains actual commands, all failed and partial flags, the scorer's matches, misses and extras, and exact artifact hashes. Raw recordings remain local and ignored. These are recorded offline commands; another audit requires new output paths and renewed exact PID/start/FD closure checks:

```bash
python3 /tmp/cse180-depth10-E5-main01-closed-review-20261203/closure.py
bash /tmp/cse180-depth10-E5-recovery02-closed-audit-20261203/run-closed.sh \
  /tmp/cse180-validation/20261203-depth10-E5-obstacle-recovery-02 /tmp/NEW_E5_RECOVERY_REVIEW
python3 /tmp/cse180-depth10-E5-cleanup-F8-closed-review-20261203/guard.py
```

| Frozen review manifest | SHA256 |
|---|---|
| Main bounded failure |`7de589e3803a7951438ac65e0de626b63ca8af800dab0dfd7b336dbc00410346` |
| Normal recovery 02 |`72750a62b4f78d0dd487bde7f591a958915f18f1111551e284be19f4784d5e0e` |
| F8 scoped cleanup |`8da6ad0ad173719fda41af871e3a8734885a8ea93198fea7c680f927c8c513ba` |

This review changed only documentation and offline evidence. No production edit, runtime control, build, acceptance JSON, tracker, roadmap or Git action was performed. Full missions, positive-person search success, E7 and complete coverage remain separate requirements.
