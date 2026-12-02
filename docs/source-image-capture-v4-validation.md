# Source-image recorder v4 format validation, 2026-12-02

The actual v4 30-second Gazebo format capture passed: **35 exact-source empty-array
images, exit 0**, `recording_only_pass:true`, `complete_duration_window`, no drops,
fault, signal or budget exhaustion. This validates retained recording format
and startup accounting for these inputs. **Deferred RGB count was zero**; no
live deferred-release behavior, person recognition, reliability, depth
localization, mission or coverage acceptance follows.

Actual directory: `/tmp/cse180-validation/20261202-camera-v4-format-01`.
The predeclared protocol used warmup 7, duration 30, empty arrays, a unique observer
node and new output while an existing root-owned Gazebo trial ran. The recorder
sent no independent motion, TF, service calls or publications and accepted no
person truth. Its production context identity was
`94de32ad44a2a5d610481659475901971e13a2cdb931a414497b0ac9611a3e1a`.

| Observation | Actual result |
| --- | --- |
| Wall duration | 30.008368616 s |
| First positive clock /fixed cutoff | 165.315 /172.315 simulated s |
| Array callbacks | 48 =13 warmup exclusions +35 retained empty sources |
| Excluded first/last received source | 165.900 /171.900 simulated s |
| Retained source interval | 172.401–189.402 simulated s |
| RGB callbacks | 242, all accepted in order; complete disposition accounting |
| RGB age evictions /remaining | 162 /80 frames |
| Shared cache high water | 80 frames /18,432,000 bytes, below 160 /64 MiB |
| Deferred /finalized decisions /pending | 0 /empty mapping /0 |
| Future-outcome accounting | true; no actual release witness |
| PPM +JSONL bytes | 8,088,466 |

Independent offline checks found 35 distinct increasing sources, all at or after
the cutoff; exact image/array stamp/frame/context equality; explicit empty-array
policy and `boxes:[]`; filenames matching source stamps; and no extra/missing
PPMs. Every image is 320×240 `rgb8`, step 960, in
`oakd_rgb_camera_optical_frame`. Each PPM has the expected `P6\n320 240\n255\n`
header and 230,400 RGB payload bytes. All PPM sizes/SHA-256 values agree with
JSONL, and PPM bytes plus JSONL bytes equal the manifest total. These checks
validate retained sidecars; no independent raw-RGB bag or visual-person claim
is supplied by this format trial.

The [evidence JSON](data/source-image-capture-v4-validation-20261202.json) pins
source/binary, build/self-test logs, actual protocol/driver/exit/raw files,
verification helpers and all 35 PPM hashes. The isolated build and self-test
exited zero with 277 pre-ROS assertions. That offline branch's
`live_capture_tested:false` remains unchanged; this later format observation is
separate evidence, not a retroactive edit of the offline result.

After all actual checks passed, the tested source
`ee75e17bf1f6d0ce271bc31298eeb427a6503f46bc834716e15107a4b7d858a8`
was promoted byte-for-byte to `docs/validation-tools/source_image_capture.cpp`.
V3 was archived unchanged with SHA
`93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb`.
The executable SHA is
`d7657902aee57096767283b0a5968bfa275c3a22e43a0ebe9658f0fcaba78a0e`.
See the [v4 guide](validation-tools/source-image-capture-v4.md) for strict
quarantine/deadline/outcome rules. Production paths, thresholds and image-time
TF/depth were not changed; earlier failed captures retain their original flags.

For reproduction with Gazebo and a real detector already running, use a NEW path:

```bash
source scripts/ros-env.bash
capture_run=$(mktemp -d /tmp/cse180-camera-v4-repro-XXXXXXXX)
capture_id=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-camera-clock-defer-20261202/build/source_image_capture --ros-args \
  -r __node:=source_image_clock_defer_format_repro \
  -p use_sim_time:=true -p acknowledge_validation:=true \
  -p source_identity:="$capture_id" -p output_directory:="$capture_run/capture" \
  -p capture_empty_arrays:=true -p warmup_sim_sec:=7.0 \
  -p duration_wall_sec:=30.0 > "$capture_run/run.log" 2>&1
printf '%s\n' "$?" > "$capture_run/run.exit"
```

These instructions were not executed again by this documentation/promotion task.
A new capture needs enough simulated progress after warmup and a separate review
of actual deferred outcomes. Empty-array format success cannot substitute for
positive-array, future-release, attached-mission/tail, long-duration, signal,
budget, person accuracy or full-mission acceptance checks.
