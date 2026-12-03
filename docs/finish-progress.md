# Finish progress

Current implementation: source `9df914ef…` with the operational10m localization
depth limit. The latest observed matrix is **11/34PASS;23not passed**.
`--full --evaluate-only` exited1/INCOMPLETE. No full mission has completed.
A gate count is not a percentage of time remaining.

```text
[done] Sensor contract and timestamp-safe C++ perception
   ↓
[done] Detector measurements and geometry-based 74-stop coverage route
   ↓
[implemented] Mission states, supervision, scan credit and recorded-home return
   ↓
[done] Depth fix + two independently checked positive short missions
   ↓
[done] Current live contract, bounded-motion and marker/GUI checks
   ↓
[HERE] Current-source fault batch and recovery checks
   ├─ service cancellation ........ passed sequential case checks
   ├─ Ctrl+C ...................... passed sequential case checks
   ├─ clock pause ................. passed sequential case checks
   ├─ covariance loss ............. running
   ├─ unreachable goal ............ queued
   └─ detector interruption ....... queued
   ↓
[todo] Positive depth loss, historical TF loss and localization-epoch fault
   ↓
[todo] Temporary obstacle and close-person diagnostic
   ↓
[todo] Remaining coverage/visibility validation and gap accounting
   ↓
[todo] Full default mission: 74 stops / 592 views + scoring + home
   ↓
[todo] Full added-person mission + second legitimate start + scoring + home
   ↓
[todo] Actual report PDF, at most two pages; render and inspect
   ↓
[todo] Whole six-package workspace ZIP; extract and build separately
   ↓
[todo] Fresh final conjunctive 34-gate acceptance test
```

The covariance test above is not the positive localization-epoch test. Each
fault case must restore inputs/parameters and complete its ordinary recovery
before the next starts. The final independent fault audit waits for the whole
batch and its owned processes to close. No active SQLite is read.

| Work | Current observed state and evidence |
| --- | --- |
| Build and checks | Prescribed build0;218Search tests and3detector tests,0failures,1existing detector skip. Original execution receipts and new read-only result/resource checks are distinguished in [the build record](depth10-build-receipts-20261203.md). |
| Source-time perception | Two normal16-view/home runs passed all20 declared checks each. All224actual admissions matched realNN/sourceRGB, depth within0ms and C++cap10 projection with image-time TF. Standing-person errors0.149326/0.236689m;0extra tracks. [Measured record](depth10-live-validation-20261203.md). |
| Navigation/scan/home | Current two-stop qualifiers completed16/16each and stopped/restored all7controller values. Home XY/yaw errors0.058535m/0.021945rad and0.080701m/0.035817rad. Independent credited Native maxima0.062381/0.055670m. These are short subsets. |
| Motion contract and markers | Current A4/B2/B3/G4 evidence supports live inputs, measured bounded-motion source correctness, stable/reset snapshots, late C++subscribers and actual RViz/Gazebo rendering. [Scope and original flags](depth10-contract-motion-markers-20261203.md), [GUI evidence](depth10-gui-observation-20261203.md). |
| Current fault batch | Service/SIGINT/clock cases have actual runner0 and8-view/home recoveries. Covariance, unreachable and detector cases follow under the predeclared existingindex4/normal0.05m goal tolerance. Current fault acceptance awaits independent closure review. |
| Positive fault cases | Depth-relay loss, unavailable historicalTF and guarded0.8m epoch-discontinuity cases have static preparation. Required real positive-input/marker/reset/recovery evidence is pending. |
| Obstacle/close pair | Source-bound test preparation exists; fixtures have not been placed and no current runtime result is claimed. Close-pair merge attribution requires two genuine NNboxes with usable depth in two images. |
| Coverage | Production remains74stops/592views. Nominal known-free misses remain3496cells/3.1464m², with continuous/3D/recognition limits. [Gap audit](coverage-gap-audit-20261203.md). Stop38/NW northern-fixture misses remain; neither75nor84stop proposal is adopted. Retained stop53 diagnostic is prepared, UNRUN. |
| Full default search | **0completed.** [Parent attempt01](full-attempt01-background-depth-20261203.md) cancelled47/592 after2background-depth extras; actual failed score/cleanup retained. Fresh current full attempt pending. |
| Combined added-person/second-start search | **0completed.** Locked five-person full scenario and legitimate second start remain required. No failed required case may be renamed diagnostic. |
| Final PDF | Source/tooling exist; the actual completed full-mission table and final rendered/inspected PDF remain pending. |
| Workspace package | Historical UNFINISHED six-package ZIP/extracted build is a checkpoint. The final report/package and new separate extracted build are pending. Validation evidence archives are separate. |
| Final acceptance | Current interim11/34PASS,23not passed. Final fresh `bash scripts/acceptance.sh --full` remains required; all required failures or pending checks must keep its exit nonzero. |

The route is chosen from map/shelf geometry and measured conditional2.7–8m
range, not person locations. The10m pixel-depth limit does not widen the range
claim. Known person positions remain in validation/scoring records. Only the
detector is Python; simulation-facing project nodes use simulated time.

Planning allowance remains **12–24 additional active hours**, subject to observed
failures. This is not a countdown or finish-time guarantee. The two full routes
dominate: settling/dwell alone requires1480simulated seconds per route, before
travel, turns, retries and return. Update the estimate after an actual full run;
short-run timing cannot establish full-route duration. The earlier one-hour
checkpoint is [a separate closeout](hour-closeout.md), not final completion.

Earlier adverse results stay in Git and their evidence records: the startup
prior/drive calibration trials, AMCL8/8a failed accuracy qualifications,
[a956's two historical short runs](amcl-lfp-proposal-repeated-short-validation-20261203.md),
[the historical basic faults](basic-faults-a956-validation-20261203.md),
[Stop38's miss/wrapper failure](e7-north-stop38-visibility-20261203.md),
[the NW miss/failed return](e7-nw-validation-20261203.md) and the cancelled full
attempt. Parent a956's9/34matrix is historical after the depth change. Passing
current checks does not rewrite any of those results.

Robot movement has one owner. Independent static work and closed-file evidence
archival run in parallel. Completed code/documentation/evidence units are
committed and pushed to `origin/main`; raw logs, model blobs and generated
archives remain ignored. Final oral explanation remains a separate student
demonstration checklist and is never automatically certified.
