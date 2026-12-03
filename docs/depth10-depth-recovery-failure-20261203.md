# Depth10 F3 depth-loss test and failed recovery — December 3, 2026

**F3 fault-and-recovery acceptance failed.** The depth-loss mission failed safely as expected, but the required ordinary recovery completed only **2/8 views**, timed out and did not return home. The case owner exited **1**, with zero surviving owned processes. The [machine-readable record](data/depth10-depth-recovery-failure-20261203.json) preserves both failures and all original false/partial flags.

This run used production source `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`, simulated time, confidence 0.5 and depth 0.3–10 m. Both missions used existing route index 17, one waypoint/eight headings, in Gazebo. The continuing warehouse launch retained its historical parent identity; actual Search/AMCL/BT/controller profiles were checked separately. Known person positions were confined to fixture validation, not used to choose robot goals. No production code or acceptance criteria were changed by this diagnostic.

## Actual outcomes

| Measurement | Injected depth-loss mission | Ordinary recovery |
|---|---:|---:|
| Mission status | failed | failed |
| Reason | `live_rgb_depth_calibration_detector` | `view_evidence_timeout_collecting` |
| Wall duration, seconds |15.702958447 |68.301512978 |
| Simulated duration, seconds |12.576 |61.416 |
| Completed views |0/8 |2/8 |
| Returned-home action |unverified/not completed |unverified/not completed |
| Mission-reported stopped/cleanup |true/all three true |true/all three true |
| Actual seven-value controller restoration |all seven matched |all seven matched |
| Search exit |1 |1 |
| Recorder / NativeV2 / CameraV5 exits |0/0/0 |0/0/0 |

The main selected Navigate UUID was independently observed EXECUTING→SUCCEEDED before the fault. The read-only C++ observer's raw records passed eight corroboration checks, including **18 simulated seconds** of fresh stopped odometry and zero command evidence. Recovery's `stopped=true` is a mission report; this packet does not claim an independently proven three-second postterminal recovery stop. The separate main zero-only guard remains **UNVERIFIED**, although its extracted fresh stopped window spans 8.136 simulated seconds. Its one invalid sample and original status remain recorded.

Root verified and stopped/continued the owned depth relay, leaving RGB and actual detector inference running. The measured detector-source advance beyond the last complete relay depth source was **4.701 simulated seconds**. Nine distinct genuine positive sources, `21259902000000` through `21263901000000` ns, each had one actual NN person box and a hash-verified source PPM; their confidence was 0.8954422474. The independent source-history collector recorded missing-depth witnesses. Search admitted none of those sources and completed zero views.

These are separate observations: the nine production Search rejection reasons were the closed localization-observation fence after finalization, not production `unmatched_depth` reasons. The relay's 96 recorded output messages matched recorded canonical input bytes/headers exactly; this does not prove delivery to Search. The earlier pre-Search helper startup failure remains failed and is not relabeled by this attempt.

## Closed recovery source diagnosis

The independent closure guard checked both owner/session PID-start tokens, eight mission/recorder/native/camera tokens and the relay token: all retired. All six recording exits were zero. Before SQL, **298 selected inodes had zero writable descriptors**; the same check passed after analysis. SQLite was opened read-only, and canonical evidence was not modified.

The recovery bag contains **791 RGB images, 802 depth images, 803 calibration messages and 157 processed-image detection arrays**. Every recorded RGB image and every detection array has an **exact depth-source timestamp match**: minimum/median/maximum nearest depth delta **0/0/0 ms**, none outside the unchanged 20 ms tolerance. All depth images are 320×240, little-endian `32FC1`, step 1280, payload 307200 bytes, in `oakd_rgb_camera_optical_frame`; all RGB images have the matching resolution/frame and `rgb8` layout.

Search explicitly logged **40 distinct `unmatched_depth` sources**. Each has an exact raw depth image. For all 40, plus the first accepted source, the existing offline TF interpolator found image-time `map`→optical transforms using only TF already recorded by that detection's recorder receipt. It used neither latest TF nor extrapolation. Thus this capture does not support a global RGB/depth source-phase change, malformed depth layout or recorded image-time TF absence as the explanation.

The first blocked post-home source illustrates the distinction:

```text
home source                 21309168000000 ns
blocked image source        21309402000000 ns   (+0.234 sim seconds)
raw RGB recorder receipt    source +0.030 s
raw depth recorder receipt  source +0.036 s
raw detection receipt       source +0.300 s
```

The raw stream proves recorder availability, not Search callback delivery. Search logged retained depth-buffer occupancies at roughly five-wall-second intervals:

```text
3, 7, 7, 8, 10, 8, 9, 12, 10, 8, 10, 12, 12
```

These are **buffer occupancies, not per-source callback counters**. Its configured depth history was 160 frames/eight simulated seconds; no `depth_header_or_age` rejection was logged. The small retained history and repeated explicit unmatched sources support receive-side source unavailability within Search. The exact DDS, callback or scheduling mechanism remains unproved because Search did not record per-source depth callback receipt.

CameraV5 saved 132 recovery frames: 53 positive and 79 empty, with no recorded capture drops. Exact header joins and SHA256 checks passed for all 174 saved PPMs across both runs. Recovery CameraV5 array receipt latency was **0.243–0.399 simulated seconds**, median **0.273**. Search's ten `processing` records had ages **3.507–4.542**, median **4.5105**. `processing.arrival_ns` is stamped when `processed_image()` runs; it is not detection callback receipt and cannot establish inference latency or DDS delay.

Static source explains an amplification path: [Search](../search/src/search.cpp) stops its view FIFO at an unavailable depth/RGB/image-time TF head until that head expires at five simulated seconds. Its positive-observation FIFO similarly waits for depth/TF. Repeated unavailable heads can hold later usable sources near expiration. This is a source-supported mechanism, distinct from proof of its transport cause. [The controller](../search/src/mission_controller.cpp) records processing age after those waits. The recovery's third heading timed out with only one eligible image; the required normal recovery therefore remains failed.

## Preserved limitations and reproduction

`source-history.exit=1`, `collection_completed=false`, `interrupted=true`, `pass=false`, `a4_contract_pass=false`, `all_inputs_available=false`, `production_no_fake_points_verified=false` and `b3_acceptance_gate_pass_claimed=false` remain unchanged. Both CameraV5 recording-only flags pass; those flags do not establish mission, recognition, localization accuracy or whole-run B3 success. No full mission, F3 PASS, complete coverage or final acceptance is claimed.

The actual invocation was owned and bounded to 1800 wall seconds plus a 120-second termination grace. This is a command record, not an instruction to rerun into the existing closed output:

```bash
timeout --signal=INT --kill-after=120 1800 bash \
  /tmp/cse180-depth10-positive-faults-v3-F3-only-static-20261203/F3/run-case.sh \
  --acknowledge-gazebo-validation F3 \
  /tmp/cse180-validation/20261203-depth10-positive-F3-02 \
  /tmp/cse180-validation/20261203-depth10-detector-owner-01 17 \
  /tmp/cse180-final-fault-prep-20261202/build/depth_relay
# Closed audit exited 1, preserving the failed ordinary recovery.
ruby /tmp/cse180-depth10-F3-closed-audit-20261203/review.rb \
  /tmp/cse180-depth10-F3-02-diagnostic-root-message-review-20261203.json \
  /tmp/cse180-depth10-F3-02-closed-diagnostic-20261203
# After the independent PID/start/FD guard, actual read-only decoder exits were 0:
ruby /tmp/cse180-depth10-F3-02-queue-diagnosis-20261203/headers.rb /NEW/raw-headers.json
ruby /tmp/cse180-depth10-F3-02-queue-diagnosis-20261203/tf-layout.rb /NEW/raw-tf-layout.json
python3 /tmp/cse180-depth10-F3-02-queue-diagnosis-20261203/check-source-tf.py
```

The last checker reads its sealed neighboring decoded JSON; a repeat audit needs a new copy/output and a renewed closure guard. The original private header decoder's namespace-error attempt is retained separately; its corrected decode had zero errors. The diagnostic manifest, **`39636a8b3c57b4e45628c91ee2633a3832cea981c5addc3c0454c81792c653fc`**, pins actual raw bags, logs, helper/source files, summaries and all 174 PPMs. Its path and further hashes are in the data record. Raw evidence stays ignored by Git.

The next task is a bounded receive-side transport measurement under the actual offered QoS, followed by a focused fix only if supported and a new complete F3 fault-and-recovery test. No tolerance, depth cap, confidence or required-view gate was relaxed here.
