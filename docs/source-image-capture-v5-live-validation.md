# V5 reliable-RGB recorder: observed stationary capture

One root-run stationary V5 transport capture completed normally over
**45.002451 wall seconds**. The independent closed-file audit verified all
**66 saved PPMs**, their sizes/hashes/layouts and recorded source/array headers.
The recorder reported no drops. This is a finite recording result, not person
recognition, localization accuracy or a long-mission zero-loss guarantee.

The actual RMW reader QoS reported reliable, volatile, keep-last, depth 50,
matching those requested fields. The saved pre-capture graph showed one
RELIABLE/VOLATILE `bridge_gz_ros_camera_image` publisher on the same RGB topic.
Actual RMW deadline/lifespan defaults resolved to Infinite and liveliness to
Automatic; the JSON retains these actual values rather than falsely matching
requested default sentinels byte-for-byte. No additional during-window endpoint
readback was collected by this audit.

| Observed recording evidence | Result |
| --- | ---: |
| Process exit / PID closure | 0 / PID1493921 absent before audit |
| Arrays received | 82 |
| Before positive local clock / predeclared warmup | 2 /14 |
| Distinct saved arrays / empty / positive | 66 /66 /0 |
| RGB callbacks, fully accounted | 396 |
| PPM bytes / frame-record bytes | 15,207,390 /45,801 |
| Source-span processed rate | 1.999877 Hz simulated |
| Arrival age median / nearest-rank P95 / maximum | 0.2955 /0.324 /0.345 sim seconds |
| Recorder-reported post-warmup drops | 0 |
| Future-RGB deferrals | 0; that live branch was not exercised |

All 82 array callbacks balance exactly: two arrived before a positive local clock,
14 fell within the unchanged 7 sim-second exclusion, and 66 were saved afterward.
Every saved source stamp was distinct/increasing, matched its array stamp/frame,
and preceded its actual save clock. All 66 files were 230,415-byte RGB PPMs at
320×240 with the expected header/payload size and exact declared SHA-256. No
unexpected extra PPM existed. Capture bytes matched PPM plus frame-record bytes.
Before reading payloads, the audit confirmed process absence, exit 0 and no writer
descriptors under the capture directory. No SQLite or live ROS/Gazebo API was used.

The source context was 55edf217. CameraV5 source SHA begins 2dd50ca1; its actual
ELF SHA begins c679825a. Application RGB-cache high-water was 80 frames/
18,432,000 bytes, below the unchanged 160-frame/64MiB bounds. No separate raw
RGB/detection bag was recorded here, so the audit checks source-header records
from the actual recorder rather than claiming an independent raw-topic rejoin.
All saved arrays were empty; no real positive box, depth localization, person
accuracy or recognition reliability was tested. Root declared the run stationary;
this packet supplies no new odometry/native motion or home-return evidence.

The earlier V4 post-warmup missing-frame result and the separate candidate55
native-accuracy qualification failure remain adverse evidence. This result does
not establish that QoS caused the earlier loss or fix that localization problem.
See the [preserved preparation](validation-tools/source-image-capture-v5.md) and
[actual evidence JSON](data/source-image-capture-v5-live-validation-20261202.json)
for full source/binary hashes, every image check, actual QoS and commands.

The actual root command is retained in
`/tmp/cse180-validation/20261202-camera-v5-stationary-01/run.sh`.
Independent audit command:

```bash
python3 /tmp/cse180-camera-v5-live-audit-20261202/audit.py
```

The audit exited0. Its scope is this already-closed capture only.
