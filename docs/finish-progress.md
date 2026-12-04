# Assignment closeout progress

On December 4 the user explicitly chose **finish the report and ZIP now** and
stop the long run. The original [assignment](../README.md) remains the reference,
but this delivery will state the unfinished checks rather than claim a completed
search. No further motion or added-person trials are planned. Historical
`CODEX_FINISH.md` campaigns remain optional records.

```text
[done] C++ search / Python detector, simulated time and source-time perception
   ↓
[done] Measured detector settings/range, warehouse route and annotated map
   ↓
[done] Height-filter build and 23/23 C++ perception cases
   ↓
[done] Bounded ordinary-person trial: 112 images, 0.19888 m error
   ↓
[stopped] Run 04 cancelled at 32/592; one person confirmed, home unverified
   ↓
[done] Actual 2-page report PDF; render and visual inspection passed
   ↓
[done] Whole six-package workspace ZIP; integrity, contents and extraction
   ↓
[done] Deliver files, demonstration commands and explicit limitations

[UNVERIFIED] Complete default full route, both-person result and return home
[UNTESTED] Partly hidden and weak-coverage added-person cases
```

Run 04 is `/tmp/cse180-validation/20261203-assignment-default-full-04`, using
source `67be38ea…`. Its closed result is `cancelled/cancel_service`, **32/592
views**, **935.902985535 wall seconds / 793.8 simulated seconds**. It confirmed
the standing person from **10 images**, with **0.240909 m horizontal error**.
The walking person was unvisited and has no current estimate. Stopped motion
and all three cleanup flags were true; the outside owner exited 1 with zero
survivors. The cancel service exited 0. The full route and recorded-home return
remain unverified; no further runtime work is scheduled for this closeout.

The [validation record](assignment-validation.md) preserves run 02's host
sleep/pause failure and run 03's cancellation at 144/592 views after a false
track at map height 3.287 m. The minimal height filter built in 9 min 11 s and
passed 23/23 perception cases. Its configurable map-z band is −0.25 to 2.5 m,
applied after image-time TF and before tracking. The ordinary-person trial at
3.5779 m produced 10/10 boxes; actual Search confirmed stable ID 0 from 112
images with 0.19888 m horizontal error. The owned fixture was removed and
verified absent before run 04. A flat floor and floor-standing people remain
assumptions; elevated people, close-person merging and in-band false points
remain limitations.

The report will distinguish those measured results from the unverified full
mission and untested cases. The planned route's modeled visibility is not a
recognition guarantee. See [detector measurements](detector-range.md),
[perception](perception.md) and [coverage plan](coverage-plan.md).

[The report](report.pdf) is two pages; both rendered pages were inspected for
readable text/table/map and clipping. The ZIP is
`/MRTP/submissions/CSE180-assignment-closeout-20261204.zip` (11,081,505 bytes).
It includes all six source packages and the exact inspected PDF. ZIP integrity,
required paths, separate extraction and extracted source identity passed.
The [package receipt](data/assignment-closeout-package-20261204.json) retains
the SHA256 and individual check results. The
separate extracted-workspace rebuild is intentionally not run for fast delivery
and must not be claimed as passed. The strict packager therefore returns 1
and retains `pass=false`. The archive includes search,
detector, gotogoal, patrol, safedrive and scout; see [SETUP](../SETUP.md) and the
[package inventory](package-readiness-20261203.md). The previous 4–5 hour estimate
was for another full route and no longer describes the requested closeout.
