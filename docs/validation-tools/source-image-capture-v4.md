# Exact-source recorder v4: bounded clock deferral

The validation-only C++ recorder now identifies `recorder_protocol_version:4`.
Its [actual 30-second format check](../source-image-capture-v4-validation.md)
passed with 35 exact-source empty-array images. **No future RGB was deferred in
that run**, so it did not exercise live quarantine/release. The 277 pre-ROS
assertions cover that policy synthetically; neither result establishes person
recognition, localization, reliability, full recording or mission acceptance.

The tested source was promoted byte-for-byte after independent format/header/
PPM/hash checks. Active source SHA-256:
`ee75e17bf1f6d0ce271bc31298eeb427a6503f46bc834716e15107a4b7d858a8`.
The tested executable remains
`/tmp/cse180-camera-clock-defer-20261202/build/source_image_capture`, SHA-256
`d7657902aee57096767283b0a5968bfa275c3a22e43a0ebe9658f0fcaba78a0e`.
The previous v3 source is retained in
[archive/source_image_capture-93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb.cpp](archive/source_image_capture-93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb.cpp).
Its SHA remains `93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb`;
old archives, binaries and capture flags are not reclassified.

## What changed

Valid RGB more than 100 ms ahead of the recorder's local ROS clock enters a
separate quarantine. It is unavailable to exact-image lookup. Release requires
**local clock ≥ the exact image stamp**, not the 100-ms admission allowance.
Elapsed wall time must be ≤5 seconds; expiry is checked before release, so later
clock catchup cannot rescue expired data. A released source must still fit the
unchanged eight-simulated-second age limit. This handles a possible local-clock
callback lag without asserting that callback order caused any previous failure.

Ready and quarantined RGB share **160 frames /64 MiB**. Future enqueue rejects
if those combined caps are full. Later ready inputs may evict oldest ready
history to maintain the shared bound; missing exact inputs remain visible drops.
Identical retained duplicates add no new image or waiting slot and do not reset
the original deadline. Conflicting same-header pixel/layout content fails
recording. Quarantined expiry, stale release, capacity rejection, unresolved
future inputs at finish, clock rewind and signals remain nonpassing.

`rgb_dispositions` accounts for every RGB callback. Separate
`future_rgb_decisions` account for each deferred image's final outcome, with
explicit pending-at-finish/finalization counts, accounting flags and shared
high-water marks. Those accounting flags alone are not release witnesses.

Everything else remains strict: valid `rgb8` and padded layout; exact nonzero
image/array/box timestamp **and frame**; no latest/nearest matching; 4-MiB payload
limit; 40 selected pending arrays with the existing five-wall-second timeout;
strictly increasing detection sources and unchanged future-array bounds; output
image/byte budgets; new paths, acknowledgment, identity and simulated-time
guards. Ordinary RGB within the existing 100-ms allowance is unchanged, and
saving still requires clock ≥ source. No quarantined image is matched early.

V3's declared warmup remains: default seven simulated seconds, finite [0,10],
anchored once at the first positive observed clock. RGB caches during warmup;
valid arrays with source strictly before the fixed cutoff are excluded and
counted separately. Post-cutoff missing images are not excused. Positive-only
capture remains the default; a full recorder must not require a positive person
detection before motion merely to arm.

## Reproduction and remaining live checks

The isolated configure/build and `--self-test` returned zero with **277
assertions**, `ROS_initialized:false` and `live_capture_tested:false`. Original
matching, warmup, storage, duplicate and signal tests are retained. Added tests
cover exact deferred release, no clock, deadline-first expiry, stale release,
shared frame/byte limits, duplicate deadline retention, conflicts, reordered
release, unresolved terminal/signal inputs and deliberately broken accounting.
These are recording-policy tests, not live transport or detection trials.

Use a NEW standalone build directory with the CMake recipe in
[source-image-capture-v3.md](source-image-capture-v3.md), setting
`capture_build=/tmp/cse180-source-image-capture-v4`. That recipe hashes the active
source and links the existing ROS C++ message libraries, JSON and OpenSSL. It
does not build the original workspace. Then run only its offline branch:

```bash
source scripts/ros-env.bash
nice -n 10 cmake --build /tmp/cse180-source-image-capture-v4/build -j1
/tmp/cse180-source-image-capture-v4/build/source_image_capture --self-test
```

Keep the original candidate build and raw runs intact. For an actual new format
capture, use the validation note's new-path command with explicit warmup and
simulated time. Record actual deferral/release counts. Positive-array recording,
attached mission/tail, long-duration collection, actual future-release transport
and live signal/budget/conflict paths still require separate evidence. Promotion
changed the independent documentation tool only, not production CI paths,
search/depth/TF behavior, person thresholds or any mission acceptance gate.
