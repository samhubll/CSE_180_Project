# Observed compressed recording and offline payload preservation

The stationary Gazebo format check on2026-12-02 closed successfully. The raw
recorder, driver, verified recorder-process death and offline conversion all
returned0. The requested30-second interval began after subscriptions armed;
the whole bag spans37.059 simulated seconds including subscription startup.
No Search or movement was launched for this check.

All **16,757 actually recorded messages** retained identical topic, receipt
timestamp and serialized payload bytes through offline conversion. Both closed
SQLite databases passed integrity checks. RGB/depth/calibration were respectively
332/348/357 messages, with332 exact three-stream source-stamp matches. Actual
images were320×240, optical frame`oakd_rgb_camera_optical_frame`, RGB`rgb8`
and depth`32FC1`; actual camera fx/fy≈221.765,cx160,cy120. These counts do not
prove missing-source continuity or detector reliability.

The installed rosbag2 file-zstd recorder writes **`compression_mode: FILE`**,
and `files[].path` names the original`.db3` while `relative_file_paths` names
the compressed`.db3.zstd`. The previous unrun full-capture template assumed
lowercase mode and matching literal paths. A new frozenv8 template validates
the actual schema and suffix mapping. CLI recording options remain
`--compression-mode file --compression-format zstd --compression-threads 1
--compression-queue-size 2`, SQLite3,1GiB/900sim-second splits and16MiB cache.

The canonical compressed part was833,987bytes and the decompressed SQLite
part approximately181MiB. A stationary scene is highly compressible; this is
not a predicted full-mission compression ratio or disk budget. No1GiB split,
sustained compression queue pressure or motion-workload performance was tested.

There was no Search publisher: mission status and markers were absent, while
the requested command-velocity topic recorded0 messages. The full template's
fourteen-topic mission contract correctly rejects this short format capture.
This check does not qualify a mission or person-accuracy acceptance gate.

Actual reproducible artifacts are under
`/tmp/cse180-validation/20261202-compressed-format-01`, pinned in the
[measured JSON](data/compressed-format-validation.json). The recorder command
is in`run.sh`, with exact sensor QoS in`bag-qos.yaml`. After verified recorder
exit, conversion used a separate copy of the canonical bag because the reader
expands compressed files beside its input:

```bash
source /tmp/cse180-validation/runtime-env.bash
run=/tmp/cse180-validation/20261202-compressed-format-01
# Already closed: all four exit markers are0; recorder PID/start token is dead.
ros2 bag convert -i "$run/conversion/input-copy" sqlite3 \
  -o "$run/conversion/convert.yaml"
# Preserve existing results; use a NEW output path when repeating inspection.
ruby docs/validation-tools/check-compressed-format.rb "$run" /tmp/NEW-format-check.json
```

The converter and readonly CDR inspection publish no ROS data. Canonical
compressed bytes match the retained input copy. Actual full14-topic capture,
all592 views, scoring and final acceptance remain required.
