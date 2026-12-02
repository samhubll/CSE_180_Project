# Exact-source camera evidence recorder

`source_image_capture.cpp` is a validation-only C++ recorder. It reads RGB,
detection arrays and the implicit simulated clock; it sends no motion, TF,
service calls or publications. No person truth or target count is accepted.
The [20-second live format check](../source-image-capture-validation.md)
recorded 22 exact-source empty-array images successfully. Positive-array and
full-mission recording remain unverified; no person-recognition claim follows.

RGB must be valid `rgb8`, with a nonzero stamp/frame and a consistent padded
row layout. An array and every box must have exactly the same source header
as the retained RGB. Matching never uses nearest/latest images. RGB history
is bounded to **8 simulated seconds /160 frames /64 MiB**; individual payloads
are capped at 4 MiB. At most 40 selected pending arrays wait up to five wall
seconds for their exact image. Invalid/reordered/missing inputs are counted.

By default only nonempty detection-array sources are saved. Each unmodified
source image becomes a binary RGB PPM, with padding removed row by row, plus
one streamed `frames.jsonl` record containing source/frame, raw boxes and
hypothesis scores, actual image layout, array-arrival simulated latency,
source identity, file size and SHA-256. No images or complete result list
accumulate in RAM. `capture_empty_arrays:=true` additionally saves processed
empty sources, explicitly named/tagged `source_empty_*` with `boxes:[]`;
this creates no people and is useful for a short recording-format check.

The default capture cap is **1,000 images /256 MiB**; configurable maxima are
10,000 images and 2 GiB. The byte cap includes PPM and JSONL bytes, excluding
the small manifest. Once exhausted, further captures are counted as dropped;
the node continues watching for terminal result/timeout and reports
`partial_budget`, never a complete recording pass.

Use an absolute, NEW output-directory path without a trailing slash.
`use_sim_time`, explicit acknowledgment and a 64-character lowercase source
identity are mandatory. Wall duration is 3–21,600 seconds (default7,200).
An optional NEW `mission_result_path` ends collection after a matching-CID,
schema1 terminal result and a bounded wall tail (default1second,max10).
SIGINT/TERM, clock rewind, invalid input or unfinished pending sources remain
explicitly partial/nonpassing. The manifest separates recording status from
mission terminal status: a valid recording is not mission success.

## Standalone build and offline checks

This does not build the original workspace or modify its CMake files.
Existing course dependencies include ROS2 rclcpp/sensor_msgs/vision_msgs,
nlohmann JSON and OpenSSL development headers. From repository root:

```bash
source scripts/ros-env.bash
capture_build=/tmp/cse180-source-image-capture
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
cmake -S "$capture_build/source" -B "$capture_build/build" \
  -DCAPTURE_PROJECT_ROOT="$CSE180_PROJECT_ROOT"
cmake --build "$capture_build/build" -j1
"$capture_build/build/source_image_capture" --self-test
```

`--self-test` runs **before ROS initialization**. It checks exact-time/frame
matching, invalid stamps/boxes/scores/layouts, padded RGB conversion, a known
SHA-256 vector, both history bounds, frame/byte boundaries, terminal identity
and distinct partial/complete status. It does not create a ROS node or prove
live capture.

The isolated build on 2026-12-02 passed all 30 pre-ROS checks (exit 0).
Build logs and the exact JSON result are retained under
`/tmp/cse180-source-image-capture/`; no live capture was run by this check.

## Live format check and reproduction

The actual 2026-12-02 run is retained at
`/tmp/cse180-validation/20261202-camera-format-01`. It exited 0 with
`recording_only_pass:true`, 22 empty RGB sources, zero nonempty sources and no
drops or budget exhaustion. All PPM hashes and stored source/header matches
were checked offline; root inspected the first source via a lossless PNG.
See the linked validation note for hashes, counts and remaining untested paths.

Keep the real detector running. A short empty-source format check uses a NEW
path and no mission file; it requests no movement:

```bash
capture_id=$(ruby scripts/acceptance-results.rb --identity)
"$capture_build/build/source_image_capture" --ros-args \
  -p use_sim_time:=true -p acknowledge_validation:=true \
  -p source_identity:="$capture_id" -p output_directory:=/tmp/new-camera-format-check \
  -p capture_empty_arrays:=true -p duration_wall_sec:=20.0
```

For a full mission, start the recorder before search, use default positive-only
capture and add `-p mission_result_path:=/absolute/NEW-result.json` with
`-p duration_wall_sec:=21600.0`. The tool refuses a result file already present
at startup. Preserve `manifest.json`, `frames.jsonl`, `images/*.ppm` and stderr.
Independently hash the retained directory using `sha256sum` after completion.

To claim a planned-view observation, join each saved exact `source_ns` with
the mission's credited view/image-time pose. The recorder alone establishes
neither waypoint validity nor recognition, occlusion, ROI-depth support,
localization accuracy or reliability. Inspect the actual pixels. Retain the
actual detector `PERFORMANCE`/parameter profile separately: this two-stream
recorder does not infer model, threshold or inference size from boxes.
