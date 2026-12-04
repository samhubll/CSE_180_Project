# Assignment validation record

The active specification is the original [README](../README.md). The extended
`CODEX_FINISH.md` suite is historical and is not the completion checklist.
No incomplete run below is a completed default-world search.

On December 4 the user explicitly requested **report and ZIP closeout now**
and stopping the long run. No further motion or added-person trials are planned.
The ordinary added-person case is verified below; partial shelf-occlusion and
weak-coverage cases are **untested**. Full-route search and recorded-home return
remain **unverified** and will be labeled that way in the delivery.

## Default-world run 02: interrupted

Production source stayed `9df914ef…`. The run failed safely at **124/592 views**
with `action_spin_timeout`, after **3329.985011 wall seconds**.
At waypoint 16 the two new workers did not finish startup within their bounded
acceptance deadlines. The previous 160 workers had clock startup times of
3.000–3.012 seconds. System log timestamps jumped twice during the failure;
the user confirmed that the host slept or was paused. This identifies an
interrupted execution context; it does not prove a particular DDS blocking
mechanism. No navigation code or timeout was changed on that evidence.

The robot stopped; its result reports worker reaping, cancellation responses
and navigation-parameter restoration. The outside owner exited 12 with zero
survivors. Home return was **unverified**. The unvisited walking person was
not found during this partial route.

One person was confirmed at `(1.045371, -0.869314)` from
**536 distinct source images**. Against standing-person
validation truth `(1,-1)`, its horizontal error was **0.138337 m**.
Truth is used only in validation; it is not a search input. This partial result
cannot supply the final full-mission report table.

Actual result and event logs remain local under
`/tmp/cse180-validation/20261203-full-default74-depth10-02/`.
The original flags and nonzero exits are unchanged.

## Fresh worker and default-world run 03: cancelled

After the interruption, the unchanged worker accepted and completed a zero-angle
Spin in 3.406 seconds; simulated-clock startup took 3.005 seconds. Its owned
processes exited 0 with zero survivors. This is one startup recovery observation,
not a replacement for the full search.

Run 03 used the normal documented launcher, without the large
raw-data capture:

```bash
bash scripts/project.sh mission full \
  /tmp/cse180-validation/20261203-assignment-default-full-03/mission.json
```

It recorded the robot's actual current localized pose as home and planned all
74 hardcoded stops/eight headings followed by return there. Both original
people were verified in the pre-run native snapshot; no test fixtures were
present. The host/container must remain awake. One existing 120-second C++
performance observer records current rate, latency and settings for the report;
it sends no motion commands.

Run 03 was deliberately **cancelled through `cancel_service` at 144/592 views**
after **3737.374282146 wall seconds** because it confirmed a false high-height
track. Its stopped and cleanup flags were all true; the outside owner exited
1 with zero survivors. Return home was **unverified**. This is a failed partial
search, not a completed default-world result.

Standing-person ID 0 ended at `(1.069546545, -0.869610930, 0.832974260)` m from
**494 distinct source images**, with **0.147776965 m horizontal error** against
validation truth. False ID 1 ended at
`(-2.894309323, -3.888972821, 3.287361919)` m from two images. Its source-image
times were `4666.401` and `4667.400` simulated seconds, with individual map
heights about `3.287` and `3.288` m. Matching source times and valid central-ROI
depth support did not make that point a plausible floor-standing person.
RGB was not recorded, so the exact background object responsible is unproved.
The original partial result remains under the run directory above.

### Height filter: build and focused ordinary-person trial

The minimal C++ fix adds configurable `min_person_height_m=-0.25` and
`max_person_height_m=2.5` bounds, applied after exact image-time TF into `map`
and before tracking. Bounds must be finite and strictly ordered; valid points
at either boundary are included. Rejections use `implausible_person_height`,
and startup logs show the configured band. Timestamp matching, median depth,
the 10 m depth cap and repeated-image confirmation are unchanged.

This is a floor-standing human prior for this flat map, whose floor is at
`z=0`; it bounds the sampled body point rather than estimating a person's full
height. Elevated people may be rejected, and false points inside the height
band remain possible. No completed full rerun or general false-positive cure
is claimed.

The prescribed `bash scripts/project.sh build` completed with exit **0** in
**9 min 11 s**; its receipt is
`/tmp/cse180-validation/20261203-height-filter-build-01/build.exit`.
`test-perception.exit` was **0**, with **23/23 C++ cases passing**, including
the three `PersonHeight` cases. The new source identity is
`67be38ea2c04770e557f8a5b053fc6e7f9d8eccfee940f168d9dd390b83d561b`.

The focused Gazebo trial `assignment_height_ordinary_20261203_02` used a fresh
ordinary-person fixture, native ID 219 at `(-5,-9,0)`. The robot viewed it north
from existing route stop 18, planned at `(-4.5,-12.5)`. The validation motion
exited **0** with zero survivors. These positions are validation geometry,
not new search waypoints or person-location inputs.

| Observed geometry | Measurement |
| --- | --- |
| Native robot pose `(x,y,yaw)` | `(-4.51678009020928,-12.54507198728163,1.59101640225255)` |
| Actual horizontal distance | `3.5778536689 m` |
| Bearing relative to native robot heading | `0.1152525293 rad` / `6.603 degrees` |
| Person aspect angle | `-1.435323722 rad` / `-82.24 degrees` |
| Occlusion | Reviewed source frame shows the whole person unobstructed |

The measured window contained **10 distinct processed images and 10 person
boxes**, each with confidence **0.6942687631**, and no extra or unassociated
boxes observed in that window. Processing was **2 simulated Hz / 1.951459365
wall Hz**; source-to-arrival latency was **0.279 / 0.294 / 0.318 simulated
seconds** (minimum / median / maximum). This single fixed-pose window does not
establish reliability across other distances, aspects or occlusions.

The generic replay reported 10/10 projections with usable depth and zero
rejections, but used its default **100 m** depth ceiling. It therefore does
**not** prove actual Search admissions under the production 10 m cap and height
band. Separately, Search itself confirmed stable marker ID 0 from **112 distinct
source images** at `(-4.878204263319679,-9.157223218485168,0.8653511204726074)` m,
with **0.19888021999 m horizontal error**. Actual admitted observations had
depth timestamp difference **0 ms** within the configured 20 ms tolerance;
startup logs confirmed the new height band. Search's owned process exited
**0** with zero survivors.

The first measurement attempt failed before collecting images because the CLI
received integer target arguments; the retry used `-5.0 -9.0 0.0`. The first
marker CLI attempt exited **124** with an invalid-context error after a host
clock jump; its retry exited **0**. Search's recorded rejections are retained:
`depth_header_or_age=12`, `stale_future_or_clock_not_ready=1`, and `stale_image=3`.
The owned fixture was removed and verified absent by the native-pose fixture
helper (exit **0**). The full default mission remains unverified; partly hidden
and weak-coverage trials are untested and will not be run for this closeout.
The final report and workspace ZIP are being prepared.

Concise evidence: [height-filter results](data/assignment-height-filter-20261203.json)
and [reviewed ordinary-person frame](assets/assignment-added-ordinary-20261203.png).

### Run 03 performance window

The existing C++ observer completed its 120-second collection and retired with
zero survivors. It received **222 distinct processed source-image stamps**:
1.999964 simulated Hz / 1.834591 wall Hz. Source-to-arrival latency was
0.291 / 0.339 / 0.429 simulated seconds (median / p95 / maximum). The camera,
map, AMCL, clock, TF and simulated-time metadata checks were true.

The observer's broader `pass` flag remains **false**, with two
`rgb_header_missing` observations. This independent receiver could not match
those RGB frames; the count/rate paragraph does not claim all its frames were
matched or accepted by Search. No repeat was run to turn that flag green.
The partial Search estimates above are separate from this observer window;
completed full-search scoring remains pending. The raw observer JSON is
`/tmp/cse180-validation/20261203-assignment-default-full-03/performance.json`.

## Default-world run 04: cancelled for requested closeout

The normal full launcher started the height-filter build (`67be38ea…`):

```bash
bash scripts/project.sh mission full \
  /tmp/cse180-validation/20261203-assignment-default-full-04/mission.json
```

The ordinary fixture was verified absent before startup, leaving the two native
default people. Startup recorded the localized home as
`(-4.490954182791199,-12.49490040698532, yaw=1.592492750101412)`.
At the user's direction, the run closed as **`cancelled`**, reason
**`cancel_service`**, at **32/592 views**, after **935.902985535 wall seconds /
793.8 simulated seconds**. The cancel service exited **0**. Stopped motion and
all three cleanup booleans were true; the outside owner exited **1** with
zero survivors.

The final result confirmed standing-person ID 0 at
`(1.2399646758527294,-0.97869200148561,0.7641261368955232)` m from **10 distinct
source images**, last source timestamp `8758902000000` ns. Horizontal error
against validation truth `(1,-1)` is **0.24090885508381532 m**, calculated as
`hypot(x-1,y+1)`. The walking person was unvisited and has **no current estimate**;
this is not a measured detector miss. Both-person full-search accuracy and
recorded-home return are **unverified**. The return error is recorded as `-1`,
an unverified sentinel rather than a measured negative error. The report and
ZIP will preserve this cancelled partial result; no further run is planned.

One read-only C++ `environment_probe` collected 120.002454 wall seconds during
motion with simulated time and the same source identity. It received 204 distinct
processed source stamps at **2.000020 simulated Hz / 1.685774 wall Hz**.
Source-to-arrival age was **0.315 / 0.369 / 0.450 simulated seconds**
(median / p95 / maximum). Both confidence thresholds were 0.5. Camera, map,
AMCL, clock, TF and simulated-time contract checks were true.

Its broader result remained **false**, with one `rgb_header_missing` rejection;
the collection and owner exited **1**, with zero owned survivors. Preserve this
independent-receiver limitation rather than treating the performance window as
an all-input matching PASS. No repeat was run to turn the flag green.
The [aggregate observer evidence](data/assignment-full04-performance-summary-20261203.json)
retains every aggregate field, flags and the original JSON hash; the 204 detailed
image records remain in the raw run directory. This short observer is not a
full-route success result.

## Delivered artifacts — December 4

The actual [report PDF](report.pdf) rendered successfully to **two pages** with
no overfull boxes; both rendered pages were visually inspected. Its SHA256 is
`c22029edd65afbff0e3f9f46b4816e0564f8d21c7c688ef424ae26bba81e321b`.
The table comes from the preserved [cancelled run](data/assignment-closeout-default-20261204.json)
and its [actual C++ score](data/assignment-closeout-default-score-20261204.json).
The score's exit 1 and incomplete flags remain unchanged.

The whole-workspace ZIP is
`/MRTP/submissions/CSE180-assignment-closeout-20261204.zip`, **11,081,505 bytes**,
SHA256 `109b64d1bcc6f0b9a5679fc77a65c214ddb5600ad79bbf07e62f869c70ef1909`.
It was packaged from commit `c6e2839`. Integrity, all six package paths, the
report path and separate extraction passed. Hashing the PDF inside the ZIP
gave the exact PDF hash above; extracted source identity matched `67be38ea…`.

The fast closeout used `--no-extracted-build`. A separate rebuild was **not
run** (`build=125`); the strict packaging script therefore exited **1** and
retained `pass=false`. The [raw packaging receipt](data/assignment-closeout-package-20261204.json)
and [path inventory](data/assignment-closeout-package-paths-20261204.json) preserve
these results. Artifact delivery does not complete the unverified full route,
walking-person result, home return or remaining added-person cases.
