# Assignment validation record

The active specification is the original [README](../README.md). The extended
`CODEX_FINISH.md` suite is historical and is not the completion checklist.
No incomplete run below is a completed default-world search.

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

## Fresh worker and current run 03

After the interruption, the unchanged worker accepted and completed a zero-angle
Spin in 3.406 seconds; simulated-clock startup took 3.005 seconds. Its owned
processes exited 0 with zero survivors. This is one startup recovery observation,
not a replacement for the full search.

The current full run uses the normal documented launcher, without the large
raw-data capture:

```bash
bash scripts/project.sh mission full \
  /tmp/cse180-validation/20261203-assignment-default-full-03/mission.json
```

It starts from the robot's actual current localized pose, records that as home,
visits all 74 hardcoded stops/eight headings and must return there. Both original
people were verified in the pre-run native snapshot; no test fixtures were
present. The host/container must remain awake. One existing 120-second C++
performance observer records current rate, latency and settings for the report;
it sends no motion commands.

Run 03 is **in progress**. Default scoring, final estimates/counts, home error
and duration remain pending. After it closes, added-person trials will use the
existing isolated fixtures and bounded observations, followed by the actual
two-page report and whole-workspace ZIP/extraction build.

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
Actual full-run localization accuracy will come from the final Search estimates
and independent default-world scoring, still pending. The raw observer JSON is
`/tmp/cse180-validation/20261203-assignment-default-full-03/performance.json`.
