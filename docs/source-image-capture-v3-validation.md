# Source-image recorder v3 format validation, 2026-12-02

The actual 30-second Gazebo format capture passed: **39 exact-source empty-array
images, collector exit 0**, `recording_only_pass:true` and
`recording_status:complete_duration_window`. This verifies the retained RGB/
detection-header format and the predeclared startup exclusion for this capture.
It does not establish person recognition, reliability, localization, a mission,
visibility, depth support, coverage or full-recording acceptance.

The [v3 guide](validation-tools/source-image-capture-v3.md) describes its fixed
source cutoff and unchanged matching/bounds. The [evidence JSON](data/source-image-capture-v3-validation-20261202.json)
pins source/binary, build and 69-check self-test logs, actual driver/exit/raw
metadata, all 39 PPM hashes and the independent offline verification results.
V1/v2 archives and previous partial captures retain their original flags.

Actual directory: `/tmp/cse180-validation/20261202-camera-v3-format-01`.
Its saved `run.sh` explicitly selected simulated time, validation acknowledgment,
`capture_empty_arrays:true`, `duration_wall_sec:30.0`, `warmup_sim_sec:7.0` and a
new output directory. No mission result was attached. The collector accepted no
person truth and sent no movement, TF, service calls or publications.

| Observation | Actual result |
| --- | --- |
| Wall duration | 30.006720063 s |
| First positive observed clock | 1977.078 simulated s |
| Fixed source cutoff | 1984.078 simulated s |
| Excluded valid array callbacks | 13 empty /0 nonempty |
| First/last received excluded sources | 1978.002 /1983.900 simulated s |
| Retained source interval | 1984.401–2003.400 simulated s |
| Detection callbacks | 52 =13 excluded +39 retained empty arrays |
| RGB callbacks | 248 accepted in order; dispositions sum to 248 |
| RGB cache at finish | 80 frames /18,432,000 bytes; 168 age evictions |
| Image layout /frame | 320×240, `rgb8`, step960 /`oakd_rgb_camera_optical_frame` |
| Capture bytes, PPM +JSONL | 9,013,156 |
| Drops /budget /signal /fault | none /false /false /empty |

Every retained source is at or after the declared cutoff, distinct and strictly
increasing. Image/array source stamps and frames agree exactly; rows have
`boxes:[]` and the explicit empty-array policy. Filenames match source stamps.
All PPMs have the expected `P6\n320 240\n255\n` header and 230,400 payload bytes;
all sizes and SHA-256 values match JSONL. There are no extra or missing PPMs.
Total PPM bytes plus JSONL bytes equal the manifest's capture byte count.
These are retained-sidecar integrity checks; this format test has no independent
raw-RGB bag and does not visually establish a person or its appearance.

The active source remains SHA-256
`93eb1c044e39184da7a92315d2792fb8384a61f5c4d435632d441d4879bda8fb`.
The tested v3 binary remains
`cca645d4e0d5e33d6e48ab220f03adca07aee4d2c962f7494c77f3c473ac047d`.
The isolated build exits were zero; its actual pre-ROS self-test exited zero with
**69 checks**, `ROS_initialized:false`, `live_capture_tested:false`. That flag
describes the offline branch, separately from this later live observation.
No source or binary rebuild was performed for this documentation task.

For reproduction, keep Gazebo and the detector running and choose a new run:

```bash
source scripts/ros-env.bash
capture_run=$(mktemp -d /tmp/cse180-camera-v3-repro-XXXXXXXX)
capture_id=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-source-image-capture-v3/build/source_image_capture --ros-args \
  -p use_sim_time:=true -p acknowledge_validation:=true \
  -p source_identity:="$capture_id" -p output_directory:="$capture_run/capture" \
  -p capture_empty_arrays:=true -p duration_wall_sec:=30.0 \
  -p warmup_sim_sec:=7.0 > "$capture_run/capture.log" 2>&1
printf '%s\n' "$?" > "$capture_run/collector.exit"
sha256sum "$capture_run/capture/manifest.json" \
  "$capture_run/capture/frames.jsonl" "$capture_run"/capture/images/*.ppm
```

These new-path commands are instructions, not another executed trial. Allow
more wall time if the simulation does not progress through warmup with enough
eligible input. Positive-array capture, attached mission/terminal tail, full
mission duration, long storage and live signal/budget/conflict cases remain
unverified by this 30-second check. Reordering/conflict tests are offline checks;
this live run reports only in-order RGB. A positive-only full recorder must arm
and cross its clock cutoff without depending on a person being visible before
motion; empty inputs are not recognition failures or fabricated positive images.
