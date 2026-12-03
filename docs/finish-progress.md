# Finish progress

Production remains source `9df914ef…`, with the 10 m localization depth limit.
The latest observed acceptance matrix is **21/34 PASS; 13 not passed**, with actual
exit 1/INCOMPLETE from `--full --evaluate-only`. This reuses current-source saved
build/test receipts; the final fresh suite remains pending. **0/2 full missions
have completed.** Gate counts are not a percentage of time remaining.

```text
[done] Sensor contract and timestamp-safe C++ perception
   ↓
[done] Detector measurements and geometry-based 74-stop route
   ↓
[implemented] Supervised navigation, scans and recorded-home return
   ↓
[done] Depth fix and two independently checked 16-view/home qualifiers
   ↓
[done] Current live contract, bounded-motion, marker/reconnect and GUI checks
   ↓
[done] F1–F7 bounded fault checks and normal recoveries, with scope below
   ↓
[done] Close-pair diagnostic: real two-box/depth/TF merge witnesses, scoring
   ↓
[done] Obstacle bounded failure, removal, 16-view/home recovery and cleanup audit
   ↓
[done] Full-run supervisor log-path correction; failed v15 attempt retained
   ↓
[parallel] Resolve coverage accounting and prepare visibility tests
   ↓
[HERE] Full default mission: run 02 active, 74 stops/592 views, score and home
   ↓
[todo] Full added-person/second-start mission, score and home
   ↓
[todo] Actual report PDF: at most 2 pages, render and inspect
   ↓
[todo] Whole six-package workspace ZIP; separate extraction and build
   ↓
[todo] Fresh final conjunctive 34-gate acceptance test
```

| Work | Actual observed scope |
| --- | --- |
| Build/tests | Prescribed build exited 0; 218 Search and 3 detector cases, 0 failures/1 existing skip. [Actual receipt scope](depth10-build-receipts-20261203.md). |
| Positive qualifiers | Two normal 16-view/home runs each passed 20 declared checks. All 224 actual admissions joined real NN/RGB, exact depth timestamps and cap 10 C++ projection/image-time TF. Standing errors 0.149326/0.236689 m, 0 extra tracks; short subsets. [Measured record](depth10-live-validation-20261203.md). |
| Contract/motion/markers/GUI | Current A4/B2/B3/G4 support the documented bounded checks, stable/reset snapshots, late subscribers and actual rendering. [Scope/original flags](depth10-contract-motion-markers-20261203.md), [GUI](depth10-gui-observation-20261203.md). |
| Basic faults | Service/SIGINT/clock/covariance passed closed checks; F1/F2 passed a later independent retry. Original batch 1/wrapper race retained. [First four](depth10-basic-faults-validation-20261203.md), [F1/F2 retry](depth10-f1-f2-retry-validation-20261203.md). Covariance is distinct from positive epoch invalidation. |
| Historical TF/epoch | F4 and F6 passed closed raw/source/cleanup checks and normal 8-view/home recovery. F4 home errors 0.003759 m/0.065272 rad; F6 home errors 0.003751 m/0.050119 rad. [F4](depth10-positive-historical-tf-validation-20261203.md), [F6](depth10-positive-epoch-validation-20261203.md). Partial observers/pending-queue limitations remain explicit. |
| Depth loss | Retry 03 passed canonical case API exit 0, 13 assessment checks, primary-stop checks and 8-view/home recovery, with return errors 0.003303 m/0.061850 rad. **Root tool exit 143 and the missing outer receipt remain unresolved**; no outer exit 0 claim. Earlier recovery failed at 2/8 and stays in acceptance history. [Retry 03](depth10-positive-depth-loss-validation-20261203.md), [failure](depth10-depth-recovery-failure-20261203.md). |
| Receive-side diagnosis | Failed recovery had 40 unmatched Search sources, each with exact recorded depth and image-time TF. The header QoS comparison found no common-window advantage; real Search perception and new staging later retained 80–81 frames. The exact cause/fix is unproved. [Transport](depth10-image-transport-probe-20261203.md), [baselines](depth10-search-perception-transport-baselines-20261203.md). Private callback diagnostics are built, UNRUN; production unchanged. |
| Close pair | The closed private D4 C++ diagnostic completed 8/8 long views/home, errors 0.004677 m/0.034940 rad, one 40-image track. At least 48 actual two-box sources include 39 qualified depth/image-time TF witnesses with premerge separation below 0.6 m. All-four scoring retains one match, three misses and diagnostic exit 1; this passes the limitation diagnostic, not person-search success. Stop and seven-value restoration passed. Pair 223/227 is removed; fresh all-25/default/physics and A4/stop/settings checks passed. Transport loss, shutdown warning and earlier preflight-schema failure remain explicit. [Measured record](depth10-close-pair-validation-20261203.md). |
| Obstacle | Main failed at 2/16 with `localization_recovery_wall_timeout` after 276.252454 wall seconds; watcher exited 0. Independent bounded-main checks passed, retaining no home return. The owned barrier was removed and defaults/health rechecked. Recovery 02 completed 16/16 views/home in 413.557 wall seconds with return errors 0.028916 m/0.038899 rad. Its driver and all job owners exited 0 with zero survivors. Independent closed-source, stop/restoration and actual Navigate/Spin cleanup checks passed; E5 and scoped F8 are registered. [Measured record](depth10-temporary-obstacle-validation-20261203.md). |
| Coverage | Production 74/592 unchanged. Nominal 3496 cells/3.1464 m² have conditional two-body accounting, while broader execution/3D domains remain unproved. [Gap audit](coverage-gap-audit-20261203.md), [critical path](coverage-critical-path-20261203.md). A [whole-cell north-wall proof](coverage-north-domain-proof-20261203.md) now accounts for the broader 1340-cell exterior union under the two declared body models. Interior/3D and recognition domains remain unproved; no route change adopted. |
| Full default | **0 complete.** Parent attempt cancelled at 47/592 after 2 background extras; [failure/fix rationale](full-attempt01-background-depth-20261203.md) retained. Current v15 attempt exited 12 at 0/592 before movement: the supervisor watched the wrapper log instead of Search's mission log. Both depth-readback log references were corrected in frozen v16, with 12 focused regression checks and unchanged criteria. Run 02 passed startup and began its first actual Navigate; production remains unchanged. [Startup failure](depth10-full-startup-failure-20261203.md) and partial recordings stay preserved. |
| Added/second start | **0 complete.** Locked five-person scenario, partial/weak visibility and legitimate second localized start remain required. Failed required cases cannot be renamed diagnostics. |
| Report/package | Report source/tooling exist; actual completed-full table/PDF/layout and final whole-workspace ZIP/extracted build remain pending. Historical UNFINISHED checkpoint is not final. |
| Final suite | Latest 21/34 PASS, 13 not passed. Final fresh `bash scripts/acceptance.sh --full` must remain nonzero until every required gate passes. Student oral explanation is a separate manual checklist. |

The latest matrix is
`/tmp/cse180-depth10-E5-F8-interim-acceptance-02-20261203/acceptance.json`.
F3 uses the predeclared canonical owned-case receipt; the separately reported
outer exit 143/missing file is preserved, with no fabricated successful outer exit.
All original partial History/zero-observer flags and adverse outcomes remain
unchanged. A later passing run does not establish a repair for the intermittent
receive-side failure.

All movement is in Gazebo; one root owner commands it. Search and validation
nodes are C++, detector alone Python, and simulation-facing ROS nodes use
simulated time. Depth remains timestamp-matched within 20 ms; localization uses
image-time TF with no latest fallback, confidence 0.5, central 50% ROI with 25 pixels/
25% support, 0.6 m association, distinct-image confirmation and stable markers.
The measured conditional 2.7–8 m model is separate from the 10 m pixel-depth cap.
Person truth stays in validation/scoring, never navigation targets or a count.

Completed units are committed and pushed to `origin/main`; raw logs, weights and
generated artifacts remain ignored. Verified [evidence archives](depth10-evidence-archives-20261203.md),
[positive-fault archive](depth10-positive-faults-archive-20261203.md) and the copied
transport baselines preserve closed data; none is the final submission ZIP/G3.
Historical localization/drive trials, startup and helper failures,
[Stop38](e7-north-stop38-visibility-20261203.md), [NW](e7-nw-validation-20261203.md)
and the interrupted full attempt retain their original scope.

Plan about 4–5 wall hours per full route, then separate time for closed-data
auditing. The cancelled parent run achieved 47 views in 1169.707 wall seconds:
144.65 views/hour, or a simple 4.09-hour extrapolation to 592 views. The two
current 16-view qualifiers took 450.653–454.307 wall seconds, implying
4.63–4.67 hours if that short-run rate continued. These are planning
extrapolations, not measurements of a completed route: travel, retries, CPU load,
return and different viewpoints can change the rate. Two routes therefore need
roughly 8–10 wall hours before audits and any reruns. Settling/dwell alone takes
1480 sim seconds per route before travel, turns and return.

The broader allowance remains 12–24 additional active hours, with unresolved
coverage/visibility and observed failures able to extend it. This is not a
countdown or completion guarantee. Update after an actual full run. The earlier
one-hour checkpoint is
[a separate closeout](hour-closeout.md), not final completion.
