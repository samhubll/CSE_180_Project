# Prospective exact-source recorder v3 startup domain

V3 adds a declared `warmup_sim_sec` parameter to the independent C++ evidence
recorder. Its default is **7 simulated seconds** and accepted values are finite
numbers in **[0,10]**. This changes the recorder's prospective observation domain;
it does not change detector, search, localization, person scoring or mission
gates. The manifest retains schema 1 and identifies `recorder_protocol_version:3`.
The [actual 30-second v3 format check](../source-image-capture-v3-validation.md)
passed with 39 exact-source empty-array images, explicit seven-second warmup
and no drops. This validates that recording-format/startup path only; it is not
a positive-detection, mission or recognition result.

## Why a separate version

The v2 20-second format capture at
`/tmp/cse180-validation/20261202-camera-v2-format-01/capture/manifest.json`
returned 1 with `recording_only_pass:false` and `recording_status:partial_inputs`.
It saved 22 images and reported one `missing_exact_rgb_history` source at
1476900000000 ns. Its first observed positive clock was 1477071000000 ns; its RGB
dispositions were 112 accepted in order and six zero-clock startup skips, with
no reported accepted out-of-order images. Thus this failed observation includes
a source from before the recorded clock/history startup. The failed result is
retained unchanged; it is not reclassified under the new policy.

The exact tested v2 source is archived at
[archive/source_image_capture-664614b39bf02c0f353ac8fc876dc1a39d683b7a1b299fe0d63a3dfa506d2fca.cpp](archive/source_image_capture-664614b39bf02c0f353ac8fc876dc1a39d683b7a1b299fe0d63a3dfa506d2fca.cpp),
SHA-256 `664614b39bf02c0f353ac8fc876dc1a39d683b7a1b299fe0d63a3dfa506d2fca`.
Its binary remains `/tmp/cse180-source-image-capture-v2/build/source_image_capture`,
SHA-256 `dcc7e87d41d052dde3c22e0b2e9540fab8e50d80a58786c5f7d7f234831f1f1b`.
V1 and its failed captures are also retained. Do not rebuild either old directory
against the current source.

## Exact declared exclusion

The first positive simulation clock observed by a tick or input callback anchors
the cutoff once:

```text
cutoff = first_positive_observed_clock + warmup_sim_sec
excluded = valid_detection_array && source_stamp < cutoff
```

The anchor never slides forward. RGB caching remains active throughout warmup.
All existing RGB validation, sorted cache, duplicate/conflict handling and
8-second /160-frame /64-MiB limits remain active, including rejection accounting.
Before any positive clock, existing zero-clock skips remain separately counted.
Only arrays that pass the existing header/box validation enter the source-based
warmup exclusion; malformed arrays still fail input validation. Excluded valid
arrays are not selected for capture, not enqueued, and not described as missing
RGB or dropped observations. Exclusion is based on source time, including a
pre-cutoff source received after warmup ends. It is not an inference-latency
exception.

A source exactly equal to the cutoff is eligible. With zero seconds, only
sources before the first observed clock are excluded. All post-cutoff source
bounds, strictly increasing detection policy, exact image/array/box headers,
pending timeouts, capacity limits, positive-only default, new-output requirements,
byte budgets, signals and terminal-result rules remain unchanged. A post-cutoff
missing image still produces `partial_inputs`; a signal/budget still cannot pass.
No nearest/latest RGB fallback is introduced.

Metadata records the duration, `warmup_first_positive_clock_ns`, fixed
`warmup_source_cutoff_ns`, RGB caching policy, total excluded array callbacks,
empty/nonempty counts, and first/last **received** excluded source timestamps.
These counts are callbacks, not distinct processed images or detection-reliability
samples. First/last are receipt order, not minimum/maximum source stamps.
Existing empty/nonempty selected-array counts describe the eligible domain.
The explicit warmup scope states that post-cutoff missing RGB is not excused.

## Offline build and next live check

Use the standalone CMake recipe in
[source-image-capture-v2.md](source-image-capture-v2.md), substituting the new
`capture_build=/tmp/cse180-source-image-capture-v3`; the recipe includes all
required C++ dependencies and embeds the active source hash. For this isolated
build the previous recipe was copied to a new directory, without changing any
workspace/CMake production files:

```bash
source scripts/ros-env.bash
capture_build=/tmp/cse180-source-image-capture-v3
mkdir -p "$capture_build/source"
# Create source/CMakeLists.txt with the linked standalone recipe and this
# repository's CAPTURE_PROJECT_ROOT, or copy the existing unchanged recipe.
nice -n 10 cmake -S "$capture_build/source" -B "$capture_build/build" \
  -DCAPTURE_PROJECT_ROOT="$PWD"
nice -n 10 cmake --build "$capture_build/build" -j1
"$capture_build/build/source_image_capture" --self-test
```

The self-test runs before ROS initialization. It retains the v2 exact matching,
bounds, duplicate/conflict, budget and signal-status checks, and adds cutoff
boundary/anchor tests, invalid durations, zero warmup, RGB cache activity during
warmup, source equality eligibility and non-exclusion of a steady-state missing
RGB source. Direct signal-handler tests are not live OS-signal capture tests.

For a new format check the simulator owner uses a 20–30-second capture with
`warmup_sim_sec:=7.0` and a new output path, wait for sufficient simulated clock
progress and at least one real eligible exact match, then check manifest cutoff,
excluded/input accounting, PPM hashes and exit. The full-run operator plans to
wait for armed subscriptions and progressing clock through the declared cutoff
before starting search. A positive-only full recorder must not require a person
detection before motion. The 30-second format procedure has now passed; full-run
readiness and execution are not established by that check. The original frozen
full-default bundle remains unchanged; a later copy needs separate review.

The isolated configure, build and pre-ROS self-test returned zero. **69 checks
passed**, with `ROS_initialized:false` and `live_capture_tested:false`.
The tested active source SHA-256 is
`93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb`.
The new binary `/tmp/cse180-source-image-capture-v3/build/source_image_capture`
has SHA-256
`cca645d4e0d5e33d6e48ab220f03adca07aee4d2c962f7494c77f3c473ac047d`.
`/tmp/cse180-source-image-capture-v3/offline-evidence.json` pins the source,
v2 archive/binary, build recipe/logs, self-test and previous v2 raw manifest.
Actual v3 startup exclusion, exact empty-array recording and zero exit are
recorded in the linked validation note. Positive arrays, attached mission/tail,
long-duration recording and live interruption/budget behavior remain unverified
by this format check. A later full-template copy does not alter this evidence.
