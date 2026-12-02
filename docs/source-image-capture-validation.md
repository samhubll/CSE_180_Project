# Source-image recorder validation, 2026-12-02

The validation-only C++ recorder passed its actual 20-second Gazebo
recording-format check: **22 exact-source empty-array images**, exit 0,
`recording_only_pass:true`. This verifies recording format and source matching
for these inputs. It is **not person recognition, reliability, localization,
mission, visibility or coverage acceptance**; no positive array was observed.

The new [tool guide](validation-tools/source-image-capture.md) documents its
bounded history/storage and standalone build. The [evidence JSON](data/source-image-capture-validation-20261202.json)
pins the source, tested binary, guide, build/self-test logs, actual driver,
raw manifest/JSONL, all 22 PPMs and the inspection PNG by SHA-256. The recorder
sent no motion, TF, service calls or publications and accepted no person truth.

## Observed format check

Actual directory: `/tmp/cse180-validation/20261202-camera-format-01`.
Its hashed `run.sh` ran the collector with simulated time, explicit validation
acknowledgment, `capture_empty_arrays:true`, a NEW `capture` directory and
`duration_wall_sec:20.0`; no mission result was attached.

| Observation | Measured result |
|---|---|
| Wall duration | 20.005646022 s |
| Source-image interval | 2231.901–2242.401 simulated s |
| Saved images /nonempty arrays | 22 /0 |
| RGB layout | 320 ×240, `rgb8`, 960-byte rows |
| Source frame | `oakd_rgb_camera_optical_frame` |
| Capture bytes, PPM +JSONL | 5,084,302 |
| Completion | `complete_duration_window`, no signal or fault |
| Dropped inputs /budget exhaustion | none /false |

The manifest reports 113 RGB messages, 23 detection arrays and three
clock-warmup skips across callbacks. After clock initialization it counted
22 empty arrays, saving all 22 with `boxes:[]`; warmup messages are not
positive detections or failed recognition trials. The output image sources
are distinct and strictly increasing. Each JSONL image/array stamp and frame
agrees exactly, and each PPM filename matches its source timestamp. Every
PPM has the expected `P6\n320 240\n255\n` header and 230,400 RGB payload bytes;
all file sizes and SHA-256 values agree with JSONL. These checks validate the
retained sidecars; there is no independent raw-RGB bag in this format test.

Root visually inspected the first saved source as
`first-source-lossless.png`, a lossless format conversion of the PPM for
viewing. No image generation, appearance change, box fabrication or
person-recognition claim was involved. The original PPM remains the source
artifact; the PNG is an inspection derivative.

## Isolated build and offline checks

The standalone CMake target compiled/linked successfully, exit 0. The final
`--self-test` exited 0 with **30 checks**, `ROS_initialized:false` and
`live_capture_tested:false`. Its coverage includes exact timestamp/frame
matching; invalid input, boxes and scores; padded RGB conversion; SHA-256;
history/storage bounds; mission identity; and partial versus complete status.
This offline branch did not initialize ROS or prove live operation.

The actual configure/build/self-test logs and standalone CMake input remain
under `/tmp/cse180-source-image-capture`; their hashes are in the evidence
JSON. The tool guide supplies the standalone build commands. No original
workspace build or production configuration change was needed for this tool.

## Reproduction with a new output directory

With Gazebo and the real detector already running, use a new run directory:

```bash
source scripts/ros-env.bash
capture_run=$(mktemp -d /tmp/cse180-camera-format-repro-XXXXXXXX)
capture_id=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-source-image-capture/build/source_image_capture --ros-args \
  -p use_sim_time:=true -p acknowledge_validation:=true \
  -p source_identity:="$capture_id" -p output_directory:="$capture_run/capture" \
  -p capture_empty_arrays:=true -p duration_wall_sec:=20.0 \
  > "$capture_run/capture.log" 2>&1
printf '%s\n' "$?" > "$capture_run/collector.exit"
sha256sum "$capture_run/capture/manifest.json" \
  "$capture_run/capture/frames.jsonl" "$capture_run"/capture/images/*.ppm
```

The directory is new; the collector itself creates the absent `capture`
subdirectory. Do not reuse the historical run. This recording command
requests no movement. Use the recorder guide's pre-ROS `--self-test` command
to reproduce offline checks. The actual historical invocation is preserved
separately in the hashed driver; these new-path commands were documented,
not run again to manufacture another observation.

Positive-array capture, full-mission operation, terminal-result/tail behavior,
long-duration storage and live signal/budget/fault cases remain unverified.
The 22 empty sources do not test planned-view person visibility, detector
thresholds, usable range, central-ROI depth or map-position accuracy.
