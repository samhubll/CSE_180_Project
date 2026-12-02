# Prospective exact-source recorder v2

Version 2 changes only the independent C++ RGB evidence recorder. Production
search, detector inference, mission gates, timestamp-matched depth and image-time
TF are unchanged. Its manifest retains schema 1 and adds
`recorder_protocol_version: 2`. Live v2 validation is still required before a
full recording; offline checks do not establish recognition or mission success.

The exact v1 source is preserved in
[archive/source_image_capture-51b91ff53415ab619dc8470690b8a2605a0e9d5d7823acc8a398b6ed544a86ff.cpp](archive/source_image_capture-51b91ff53415ab619dc8470690b8a2605a0e9d5d7823acc8a398b6ed544a86ff.cpp).
Its SHA-256 is `51b91ff53415ab619dc8470690b8a2605a0e9d5d7823acc8a398b6ed544a86ff`;
the original binary remains at
`/tmp/cse180-source-image-capture/build/source_image_capture`, SHA-256
`704e8ef9b46a46168265c04d7a04fa2d65825800634439911f37725ad3b02026`.
Do not rebuild that historical build directory against the new source.

## Reason for the prospective change

The actual v1 capture at
`/tmp/cse180-validation/20261202-amcl-local-range-live01/camera/manifest.json`
finished with `collection_completed:true`, `recording_only_pass:false`,
`recording_status:partial_inputs`, three
`rgb_duplicate_reordered_or_outside_history` rejections and three
`missing_exact_rgb_history` drops. Both last-drop timestamps are
332502000000 ns. It retained 596 source PPMs. An independent offline check found
all 56 distinct credited mission sources among those rows and verified all 596
PPM hashes. The matching smoke mission completed 16 views and returned home;
that does not convert a partial recorder result into a recording PASS.

V1 rejects every RGB source timestamp at or below the newest seen timestamp.
That incorrectly rejects a unique, still-valid late arrival. V1's append-only
history would also make oldest-first age eviction incorrect if that callback
restriction were merely removed. However, its lumped diagnostic does **not**
identify whether these three actual messages were reordered, duplicate, stale or
future, and it does not prove that accepting late input fixes this actual case.
The old result and raw files remain unchanged and nonpassing.

## Cache and accounting

The cache is sorted by source timestamp and still retains at most **8 simulated
seconds, 160 RGB frames and 64 MiB**, with each valid RGB payload at most 4 MiB.
A unique in-window late image can be inserted at its source-time position.
Capacity or age eviction removes the oldest source first; even a valid insertion
can immediately be evicted under a full cache. No larger history is implied.
An image more than 100 ms ahead of the current simulation clock is rejected;
the exact 100 ms future and eight-second age boundaries are inclusive. An exact
future image inside the allowance is not saved until the clock reaches its stamp.

Matching remains exact nonzero timestamp **and frame**. There is no nearest or
latest fallback. A duplicate of a retained header is ignored only if width,
height, encoding, row step, endian flag and every payload byte are identical.
It creates no new retained frame, byte charge or source-image record. A repeated
header with different content/layout invalidates that cached header and ends
recording with a fault, including if an earlier copy was already saved. Duplicate
comparison is explicitly limited to retained headers; the cache does not keep an
unbounded lifetime payload/hash ledger after eviction.

`rgb_dispositions` separately counts accepted in-order images, accepted
out-of-order images, ignored identical duplicates, rejected conflicts, rejected
future/stale images, invalid input and startup clock skips.
`rgb_dispositions_accounted` requires their sum to equal `rgb_received`.
`rgb_history_evictions` reports age/frame/byte eviction reasons; retained counts
and bytes are saved separately. Benign reordering or an identical copy is not an
input loss; actual invalid/future/stale/conflicting inputs remain drops/faults.
Detection arrays retain the v1 strictly increasing source-time policy, with
separate future, stale, duplicate and reordered rejection reasons.

Selected arrays wait in increasing source order: a later exact RGB is not
written ahead of an older pending source. The oldest pending source must match
or reach the existing eight-simulated-second / five-wall-second rejection bound.
The 40-pending-array limit, exact per-box header checks, positive-only default,
new-file-only output, PPM/JSONL byte budget, matching terminal-result checks and
signal/partial-result behavior remain in force. SIGINT/TERM cannot pass;
exhaustion cannot pass; missing exact RGB still cannot pass.

## Isolated reproduction

Use a new standalone directory, with the existing course C++ dependencies
(rclcpp, sensor_msgs, vision_msgs, nlohmann JSON, OpenSSL). This is not an original
workspace build and does not initialize ROS or contact Gazebo when `--self-test`
is used. Run from the repository root:

```bash
source scripts/ros-env.bash
capture_build=/tmp/cse180-source-image-capture-v2
mkdir -p "$capture_build/source"
cat > "$capture_build/source/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(source_image_capture_standalone LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
set(capture_source "${CAPTURE_PROJECT_ROOT}/docs/validation-tools/source_image_capture.cpp")
file(SHA256 "${capture_source}" capture_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${capture_source}")
add_executable(source_image_capture "${capture_source}")
target_compile_definitions(source_image_capture PRIVATE SOURCE_IMAGE_CAPTURE_SHA="${capture_sha}")
target_link_libraries(source_image_capture nlohmann_json::nlohmann_json OpenSSL::Crypto)
ament_target_dependencies(source_image_capture rclcpp sensor_msgs vision_msgs)
CMAKE
nice -n 10 cmake -S "$capture_build/source" -B "$capture_build/build" \
  -DCAPTURE_PROJECT_ROOT="$PWD"
nice -n 10 cmake --build "$capture_build/build" -j1
"$capture_build/build/source_image_capture" --self-test
```

The actual isolated build here copied the previous standalone CMake recipe,
which pins the same absolute repository source path, into the new v2 directory.
Its logs and self-test output are retained there. Tests exercise exact late RGB
lookup, sorted insertion/eviction, inclusive/exclusive time boundaries,
identical/conflicting content, strict frame matching, memory bounds, malformed
RGB/boxes, byte-budget overflow, terminal identity and signal/nonpassing status.
No live v2 recording or frozen full-default driver modification is performed by
this source change. The simulator owner must validate v2 with new unique output
paths, preserve the v1 failure, then review a separate full-driver update.

Observed isolated configure and build exits were both zero. The pre-ROS self-test
returned zero with **54 checks passed**, `ROS_initialized:false` and
`live_capture_tested:false`. Signal checks directly invoke the flag handler and
check nonpassing status precedence; they are not a live OS-signal capture test.
The tested active source SHA-256 is
`664614b39bf02c0f353ac8fc876dc1a39d683b7a1b299fe0d63a3dfa506d2fca`;
the new binary at `/tmp/cse180-source-image-capture-v2/build/source_image_capture`
has SHA-256
`dcc7e87d41d052dde3c22e0b2e9540fab8e50d80a58786c5f7d7f234831f1f1b`.
The source SHA is embedded in this binary and emitted in its capture manifest.
`/tmp/cse180-source-image-capture-v2/offline-evidence.json` pins the source,
archive, old/new binaries, guide, build recipe/logs, self-test and historical
v1 raw artifacts. No live v2 pass is asserted.
