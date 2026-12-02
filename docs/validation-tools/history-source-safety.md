# Prospective history-source safety protocol v2

This is a **new collector protocol**, not a reinterpretation of old evidence.
The byte-exact former C++ source is archived as
`archive/environment_history_probe-3429496cd612499283d5c0efb1b8720080c324866298cf7fc83973bac9b9e52c.cpp`
(SHA-256 is the filename suffix). Existing F4 and other historical captures
retain their original collector identity, measurements, false pass flags and
scope. In particular, the three local-scan-live01 cohorts are not relabeled.

The previous `historical` predicate required every received eligible array to
resolve without rejection. Thus a safely rejected missing depth or historical
TF source also made `image_time_tf`, `preserved_headers` and `bounded_history`
false. Sensor transport availability and source correctness are different
measurements: the sensor contract already observed 162/165 exact RGB-depth
pairs, and requires unavailable historical inputs to retry or reject.

## New measurements

* `image_time_tf` checks at least two distinct accepted sources, each with its
  exact received RGB stamp/frame, depth within **20 ms**, finite image-time
  map/base/optical transforms and no latest-transform substitution. Accepted
  rows expose source/RGB/frame, requested/returned TF stamps, arrival age,
  final decision age and verified box-header status.
* `preserved_headers` requires zero observed malformed-array or box-header
  violations. Box mismatches are explicitly rejected, rather than entering
  the accepted cohort. Missing receiver history is separately unavailable.
  `positive_box_header_witness_observed` distinguishes real positive-box
  evidence from an empty-array cohort; no positive witness is invented.
* `bounded_history` requires complete outcome/record accounting, zero hidden
  overflow, measured high-water counts within the existing limits and the
  unchanged **5 simulated-second** accepted-source limit. Age is checked
  immediately before accepting, including after diagnostic work; an image
  arriving at age 4.9 s cannot be accepted after age 5 s. The existing **2 wall
  second** retry limit is checked before retry and final acceptance. A source
  may wait for its timestamp; future data is not accepted before source time.
* `availability`, `outcome_counts`, `all_inputs_available`,
  `post_warmup_history_available` and `rejections` retain the losses. No minimum
  availability fraction is invented. Safe missing-history rejection can
  coexist with correct accepted sources; it cannot become 100% availability.

Every array received during collection is accounted exactly once as accepted
or a logged warmup, malformed, duplicate/reordered or rejected decision. Retry
attempts do not add inputs. Remaining pending arrays are finalized as explicit
rejections. Accepted and drop record overflows are counted and fail complete
accounting, rather than hiding an unmeasured tail. High-water values are for
retained containers after their existing bounded insertion/eviction operation.

The collector retains its **12 s /1600-header** RGB/depth and odometry history,
**128 pending arrays**, **20,000 accepted/drop records**, source-time odometry
match within **150 ms**, final one-wall-second drain, configured warmup,
camera/calibration/covariance checks and unchanged motion classification.
These collector limits do not replace production search's **8 s /160-depth**
history. Confidence consistency, at least two moving and two processed
sources, rate at least **0.001 simulated Hz**, maximum arrival latency within
**0–5 s**, full capture duration and signal/clock criteria remain required.

`b3_motion_source_contract_pass` and `pass` describe only this independent
collector's observation contract. `b3_metrics` intentionally has **no**
`no_fake_points` boolean. Top-level `collector_publishes_no_points:true` says
only what this tool does; `production_no_fake_points_verified:false`,
`requires_production_corrob:true` and `b3_acceptance_gate_pass_claimed:false`
make the limit explicit. The unchanged acceptance validator cannot accept a
B3 submission solely by copying this collector's metrics. Actual search
source-tagged acceptance/rejection evidence, positive-box source preservation
and the separate missing-history/F4 checks must corroborate production safety.

## Offline checks and required new live evidence

`environment_history_probe --self-test` runs before ROS initialization. Pure
policy checks cover missing depth on both sides, unavailable historical TF
despite an available latest diagnostic, finite-transform failure, RGB/header
errors, exact ±20 ms and one-nanosecond-outside boundaries, pending age expiry,
future-source waiting, accounting loss, pending/record overflow, retry boundary,
interrupted/incomplete capture and zero accepted sources. A mixed fixture
retains a safe rejection while validating its two accepted sources; availability
and source safety therefore remain distinguishable. These checks do not
exercise live ROS, simulate robot dynamics or establish production behavior.

On 2026-12-02 the NEW isolated build at
`/tmp/cse180-history-source-safety-v2/build` configured and compiled/linked
successfully (both exits 0). Its `--self-test` passed **33 checks**, exit 0,
with `ROS_initialized:false` and `live_capture_tested:false`. Actual logs,
exit files, hashes and JSON output are retained in the parent directory.
The collector C++ source SHA-256 is
`ff7708afb447d5d3ed5afbb2f997cf5a29fd17ce5323d203fa9521558f6b3c02`.

Use a NEW isolated build directory and existing unchanged CMake target:

```bash
source scripts/ros-env.bash
history_build=$(mktemp -d /tmp/cse180-history-v2-build-XXXXXXXX)
cmake -S docs/validation-tools -B "$history_build"
cmake --build "$history_build" --target environment_history_probe -j1
"$history_build/environment_history_probe" --self-test
```

Before live execution, predeclare protocol v2, its source/binary hashes, the
production identity, warmup, duration, normal motion/turn schedule and NEW
output/log paths. Record real detector/search parameters and keep both active
through the entire capture. Retain source-tagged accepted and rejected rows,
actual rate/arrival and decision latency, raw source-time TF/scan/odometry,
positive RGB/boxes and production acceptance/rejection evidence. Losses remain
reported; numerical matching, confidence, view/yaw, home and person-scoring
gates are not relaxed. A complete full-route or B3 acceptance claim still
requires its separate observed checks. The [new 90-wall-second live cohort](../history-source-safety-validation.md)
passed the collector's observation/source contract with 110 accepted empty
arrays and 14 explicitly excluded warmup sources. It provides no positive-box,
production-no-fake-points, B3 acceptance-gate or mission PASS.
