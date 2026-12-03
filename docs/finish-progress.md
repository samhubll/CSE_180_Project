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
[done] Height filter: prescribed build, 23/23 C++ cases, ordinary-person trial
   ↓
[HERE] Retry default-world full search: 74 stops / 592 views
   ↓
[next] Check both default people, errors, false positives and return home
   ↓
[next] Bounded partly hidden / weak-coverage trials
   ↓
[next] Actual report PDF, at most 2 pages; render and inspect
   ↓
[next] Whole six-package workspace ZIP; integrity and extraction/build check
   ↓
[next] Final assignment checklist and demonstration commands
```

Run 04 is now active at
`/tmp/cse180-validation/20261203-assignment-default-full-04`, using the normal
launcher and the height-filter build. Only the two original people were present
in the verified fixture-removal snapshot. Its full result and return remain
unverified until it finishes.

The prior run, `/tmp/cse180-validation/20261203-assignment-default-full-03`,
was deliberately cancelled at **144/592 views**, after **3737.374282146 wall
seconds**, when it confirmed a two-image false track at map height **3.287 m**.
Its standing-person estimate had **0.147777 m horizontal error** from 494 images.
The robot stopped and cleanup flags were true; the outside owner exited 1 with
zero survivors. Home return remains unverified. RGB was not recorded, so the
exact background object is unknown. [Run 02 and run 03 results](assignment-validation.md)
remain failed partial runs; the user confirmed the host sleep/pause during
run 02.

The height fix built successfully in **9 min 11 s** and passed **23/23 C++
perception cases**, including three height cases. Source identity is
`67be38ea…`. It applies configurable inclusive map-z bounds **−0.25 to 2.5 m**
after image-time TF and before tracking. A focused ordinary-person trial at
**3.5779 m**, with the whole person visibly unobstructed, produced 10/10 boxes
at confidence **0.6943** and about **1.9515 wall Hz**. Search separately confirmed
stable ID 0 from **112 images**, with **0.19888 m horizontal error** and actual
depth matching difference 0 ms. Search retired with exit 0 and zero survivors.
The generic 100 m replay is separate from actual Search admissions. Failed
CLI attempts and startup/stale rejections remain in the
[validation record](assignment-validation.md). The owned fixture was removed
and verified absent (exit 0) before the default-world retry.

The filter assumes a flat floor at z=0 and floor-standing people; elevated
people and false points inside the band remain limitations. The unchanged
settings are confidence 0.5, 10 m depth cap, 20 ms matching, image-time TF,
0.6 m merging and two distinct-image confirmation. A completed default-world
result and partly hidden / weak-coverage observations are still pending.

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

At the recent short/full-prefix rates, allow roughly 4–5 wall hours for a fresh
full route, plus remaining added trials and report/package preparation.
This is a planning estimate, subject to actual failures. Existing
fault/geometry evidence is preserved without expanding those campaigns.
