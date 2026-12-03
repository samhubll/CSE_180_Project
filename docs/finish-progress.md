# Finish progress

Production remains source `9df914ef…`, with the10m localization depth limit.
The latest observed acceptance matrix is **18/34PASS;16not passed**, actual
exit1/INCOMPLETE from `--full --evaluate-only`. This reuses current-source saved
build/test receipts; the final fresh suite remains pending. **0/2 full missions
have completed.** Gate counts are not a percentage of time remaining.

```text
[done] Sensor contract and timestamp-safe C++ perception
   ↓
[done] Detector measurements and geometry-based74-stop route
   ↓
[implemented] Supervised navigation, scans and recorded-home return
   ↓
[done] Depth fix and two independently checked16-view/home qualifiers
   ↓
[done] Current live contract, bounded-motion, marker/reconnect and GUI checks
   ↓
[done] F1–F7 bounded fault checks and normal recoveries, with scope below
   ↓
[HERE] Close-pair diagnostic:8long views/home done; depth/TF/merge audit pending
   ↓
[todo] Remove pair; temporary obstacle and normal16-view/home recovery
   ↓
[todo] Retained-view visibility tests and unresolved coverage accounting
   ↓
[todo] Full default mission:74stops/592views, score and home
   ↓
[todo] Full added-person/second-start mission, score and home
   ↓
[todo] Actual report PDF:at most2pages, render and inspect
   ↓
[todo] Whole six-package workspace ZIP; separate extraction and build
   ↓
[todo] Fresh final conjunctive34-gate acceptance test
```

| Work | Actual observed scope |
| --- | --- |
| Build/tests | Prescribed build0;218Search and3detector cases,0failures/1existing skip. [Actual receipt scope](depth10-build-receipts-20261203.md). |
| Positive qualifiers | Two normal16-view/home runs each passed20declared checks. All224actual admissions joined realNN/RGB, exact depth timestamps and cap10 C++ projection/image-timeTF. Standing errors0.149326/0.236689m,0extra tracks; short subsets. [Measured record](depth10-live-validation-20261203.md). |
| Contract/motion/markers/GUI | CurrentA4/B2/B3/G4 support the documented bounded checks, stable/reset snapshots, late subscribers and actual rendering. [Scope/original flags](depth10-contract-motion-markers-20261203.md), [GUI](depth10-gui-observation-20261203.md). |
| Basic faults | Service/SIGINT/clock/covariance passed closed checks; F1/F2passed later independent retry. Original batch1/wrapper race retained. [Firstfour](depth10-basic-faults-validation-20261203.md), [F1/F2retry](depth10-f1-f2-retry-validation-20261203.md). Covariance is distinct from positive epoch invalidation. |
| HistoricalTF/epoch | F4andF6passed closed raw/source/cleanup checks and normal8/home. F4home0.003759m/0.065272rad; F6home0.003751m/0.050119rad. [F4](depth10-positive-historical-tf-validation-20261203.md), [F6](depth10-positive-epoch-validation-20261203.md). Partial observers/pending-queue limitations remain explicit. |
| Depth loss | Retry03canonicalcaseAPI0/13assessmentchecks/primary-stop/8home passed, return0.003303m/0.061850rad. **Roottool143 and missing outer receipt remain unresolved**; noouter0claim. Earlier recovery2/8failed and stays in acceptance history. [Retry03](depth10-positive-depth-loss-validation-20261203.md), [failure](depth10-depth-recovery-failure-20261203.md). |
| Receive-side diagnosis | Failed recovery had40Searchunmatched sources, each with exact recorded depth and image-timeTF. HeaderQoScomparison found no common-window advantage; realSearchperception and new staging later retained80–81frames. Exact cause/fix is unproved. [Transport](depth10-image-transport-probe-20261203.md), [baselines](depth10-search-perception-transport-baselines-20261203.md). Private callback diagnostics are built, UNRUN; production unchanged. |
| Close pair | Positivefixture219removed; all25original includes/defaultIDs/physics verified. Lockedpair223/227source/native/body checks passed. PrivateD4C++diagnostic completed8/8long views/home, errors0.004677m/0.034940rad, one40-image track; at least48actualtwo-box sources. Final closure, cap10 premerge projection/TF and all-four one-to-one diagnostic scoring remain pending. Earlier preflight-schema failure is retained. |
| Obstacle | Fixed-barrier protocol and false/pending root drafts exist. Current live obstacle run, removal and normal16/home recovery remain unverified. |
| Coverage | Production74/592unchanged. Nominal3496cells/3.1464m² have conditional two-body accounting, while broader execution/3D domains remain unproved. [Gap audit](coverage-gap-audit-20261203.md), [critical path](coverage-critical-path-20261203.md). Retained53then56tests precede any geometry-based route change. |
| Full default | **0complete.** Parent attempt cancelled47/592after2background extras; failed evidence retained. [Failure/fix rationale](full-attempt01-background-depth-20261203.md). Current full run pending. |
| Added/second start | **0complete.** Locked five-person scenario, partial/weak visibility and legitimate second localized start remain required. Failed required cases cannot be renamed diagnostics. |
| Report/package | Report source/tooling exist; actual completed-full table/PDF/layout and final whole-workspace ZIP/extracted build remain pending. Historical UNFINISHED checkpoint is not final. |
| Final suite | Latest18/34PASS,16not passed. Final fresh `bash scripts/acceptance.sh --full` must remain nonzero until every required gate passes. Student oral explanation is a separate manual checklist. |

The latest matrix is
`/tmp/cse180-depth10-positive-faults-current-acceptance-20261203/acceptance.json`.
F3uses the predeclared canonical owned-case receipt; the separately reported
outer143/missing file is preserved, with no fabricated successful outer exit.
All original partial History/zero-observer flags and adverse outcomes remain
unchanged. A later passing run does not establish a repair for the intermittent
receive-side failure.

All movement is in Gazebo; one root owner commands it. Search and validation
nodes are C++, detector alone Python, and simulation-facing ROS nodes use
simulated time. Depth remains timestamp-matched within20ms; localization uses
image-timeTF with no latest fallback, confidence0.5, central50%ROI with25pixels/
25%support,0.6m association, distinct-image confirmation and stable markers.
The measured conditional2.7–8m model is separate from the10m pixel-depth cap.
Person truth stays in validation/scoring, never navigation targets or a count.

Completed units are committed and pushed to`origin/main`; raw logs, weights and
generated artifacts remain ignored. Verified [evidence archives](depth10-evidence-archives-20261203.md),
[positive-fault archive](depth10-positive-faults-archive-20261203.md) and the copied
transport baselines preserve closed data; none is the final submission ZIP/G3.
Historical localization/drive trials, startup and helper failures,
[Stop38](e7-north-stop38-visibility-20261203.md), [NW](e7-nw-validation-20261203.md)
and the interrupted full attempt retain their original scope.

Planning allowance remains12–24additional active hours, subject to observed
failures; this is not a countdown or guarantee. The two full routes dominate:
settling/dwell alone takes1480sim seconds per route before travel, turns and
return. Update after an actual full run. The earlier one-hour checkpoint is
[a separate closeout](hour-closeout.md), not final completion.
