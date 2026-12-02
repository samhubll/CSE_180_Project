# Source-image recorder v5: reliable RGB transport

V5 changes only the RGB subscription transport to reliable/volatile,
keep-last depth 50. It adds protocol 5 and metadata for both the requested QoS
and the actual RMW subscription QoS returned by `get_actual_qos()`. Unknown
policy values are reported as unknown. Detection QoS and every recording gate
remain unchanged. V4 canonical source, binary and failed evidence are preserved.

The closed candidate55 qualification completed 16 views/home in 605.656 wall
seconds, but its V4 recorder correctly failed `partial_inputs`: one unmatched
RGB source 81.900 s, after the 68.434 s warmup cutoff and before mission start 87.696 s.
All 57 credited images were present, which does not excuse the earlier post-
warmup loss. The saved graph showed the RGB publisher RELIABLE/VOLATILE; V4
requested BEST_EFFORT/depth 5. This motivates the transport change, but does not
prove QoS caused that loss or promise future zero loss. Its separate native
accuracy qualification failure is unaffected by this recorder change.

The recorder's RGB history remains 8 sim seconds/160 frames/64MiB, with 7 sim-second
warmup, exact nonzero source/frame/box-header matching, bounded future quarantine,
5 wall-second pending waits, source ordering, PPM hashes, output budgets and original
pass/failure logic. The middleware queue depth50 is separate from that unchanged
application-cache bound. Search's depth history, detector confidence, localization,
robot goals and source-time TF are untouched. Only the detector remains Python;
this robot-side recorder is C++.

New source: [source_image_capture_v5.cpp](source_image_capture_v5.cpp).
Standalone build/output is `/tmp/cse180-camera-reliable-v5-20261202`; canonical
and copied source bytes match. The isolated nice15/-j1 build exited 0, and 279
pre-ROS checks passed: all 277 original recording-policy checks plus two QoS
metadata serialization cases. No ROS node or live transport test ran here.

```bash
source /opt/ros/jazzy/setup.bash
cmake -S /tmp/cse180-camera-reliable-v5-20261202 -B /tmp/NEW_v5_rebuild
cmake --build /tmp/NEW_v5_rebuild -j1
/tmp/NEW_v5_rebuild/source_image_capture --self-test
```

Root must bind a NEW owned capture/qualification harness to this new source SHA,
binary SHA and protocol 5; never substitute it silently under V4 pins. Before
claiming actual transport success, root records the live RGB publisher/subscriber
endpoint graph and confirms this reader requests/actually reports reliable,
volatile and depth 50, against the same observed reliable publisher. Save that
readback beside the actual finalized V5 manifest's `RGB_subscription_qos`.
A declared real stationary/mission repeat must retain all empty/nonempty arrays,
exact source/PPM joins and every original failure flag. Keep partial data partial.
No successful live recording, zero-loss claim, native accuracy, source qualification
or full acceptance follows from this source/build preparation.
