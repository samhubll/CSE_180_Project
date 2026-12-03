# Assignment finish progress

The active scope is the original [project assignment](../README.md), as requested
by the user on December 3. `CODEX_FINISH.md` and its extended 34-gate suite are
historical work, not the current completion checklist. Their failed/pending
results remain unchanged.

```text
[done] search C++ package and Python person detector; build/setup
   ↓
[done] Sensor/TF inspection and measured detector range/threshold
   ↓
[done] Hardcoded warehouse route and annotated waypoint map
   ↓
[done] Timestamp-matched median depth, image-time TF, merging and RViz markers
   ↓
[HERE] Default-world full search: run 03 active, 74 stops / 592 views
   ↓
[next] Check both default people, errors, false positives and return home
   ↓
[next] Bounded added-person trials: ordinary, partly hidden and weak coverage
   ↓
[next] Actual report PDF, at most 2 pages; render and inspect
   ↓
[next] Whole six-package workspace ZIP; integrity and extraction/build check
   ↓
[next] Final assignment checklist and demonstration commands
```

The current full run is `/tmp/cse180-validation/20261203-assignment-default-full-03`.
It uses the normal project launcher and executes the unchanged route with fewer
background recorders. [Run 02 stopped safely after a host sleep/pause](assignment-validation.md)
at 124/592; its partial result is preserved. Production source remains `9df914ef…`, with confidence 0.5,
10 m depth cap, 20 ms matching and image-time TF. The prior startup failure and
background-depth false-track attempt remain documented; no failed run is renamed
a completed search. A completed default-world result is still pending.

Completion requires actual default-world estimates for both people within about
0.5 m, the final observation counts, stopped return to the recorded start, and
honest added-person observations. Additional placements are bounded trials;
a second full mission, a second starting pose, more fault campaigns and universal
physical coverage proofs are not required by the revised scope.

The range/settings, source-time perception and map plan are already recorded in
[detector-range.md](detector-range.md), [perception.md](perception.md) and
[coverage-plan.md](coverage-plan.md). The 74-stop model includes every nominal
reachable-safe floor center and retains 3.1464 m² of generic edge-floor gaps.
Modeled visibility is not a guarantee of recognition or full-body visibility;
remaining coverage and occlusion limitations will be stated in the report.

The report source and packaging command already exist. The final measured PDF,
ZIP and extraction build remain pending. The workspace includes search,
detector, gotogoal, patrol, safedrive and scout. Build/runtime commands are in
[SETUP.md](../SETUP.md); [the package inventory](package-readiness-20261203.md)
records source contents and external dependencies.

At the recent short/full-prefix rates, allow roughly 4–5 wall hours for one full
route, plus added trials and report/package preparation. This is a planning
estimate, subject to actual failures; update it from the current run. Existing
fault/geometry evidence is preserved without expanding those campaigns.
