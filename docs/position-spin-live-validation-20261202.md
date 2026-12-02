# Position then Spin trial, 2 December 2026

Source `8d245bfe7bf56b760884ab49a72c17297bce6e738d6b03ce3166b297367ac94c` **failed at 8/16 views** with `achieved_pose_gate_failed`, after **346.666234 wall seconds** (218.292 sim seconds). The first stop's eight views completed; the second stop earned no view credit. Home was unverified. The robot stopped and all three cleanup checks were true. Raw bag, native pose and source-image recorders each exited 0; those recording results do not turn the failed mission into a pass.

The predeclared experiment kept the inner XY goals, progress radii and strict view/home acceptance gates. GoToPose accepted any normalized final yaw with its 3.2 rad position-phase allowance. After successful actual outer-XY arrival and stopping, a separate bounded MRTP Spin attempted the original heading. The trial used the actual current legitimately navigated pose, with four ordinary no-motion AMCL requests and no teleport or truth pose initialization. It preceded the subsequent AMCL profile experiment; this source and failure remain separate.

At the tight second stop, both position actions and both following Spins returned success. The controller then rejected the actual XY errors:

| Attempt | Position arrival: XY / yaw error | Spin result | Post-Spin logged XY / yaw error | Consequence |
| --- | --- | --- | --- | --- |
| 1 | 0.015990 m / 1.929541 rad | Success | 0.060863 m / 0.000661 rad | Outside the unchanged 0.05 m gate; one corrective Navigate |
| 2 | 0.022622 m / 2.851875 rad | Success | 0.111393 m / 0.007915 rad | Outside 0.05 m; shared attempt budget exhausted |

Successful action results supplied no view credit and no return-home success. [The evidence JSON](data/position-spin-live-validation-20261202.json) preserves actual event stamps, targets, worker results, strict errors and the complete protocol.

Offline replay paired the literal position-alignment, Spin-result and failed-gate event timestamps with recorded source-time TF and native root poses. Native/odom TF brackets were at most 50 ms; map←odom used recorded bracketing translation/yaw without extrapolation. These event logs omit `current_pose.source_ns`, so this is an event-time reconstruction, not an assertion that every reconstructed pose equals the slightly older control sample. For example, attempt 2's reconstructed position-arrival XY error was 0.025756 m versus the logged 0.022622 m; its failed-gate reconstruction was 0.110683 m versus the logged 0.111393 m.

| Position alignment → failed gate (sim s) | Native root net XY / path length | Odom TF net XY | Map-estimated net XY |
| --- | --- | --- | --- |
| 3213.999 → 3221.388 | 0.000193 / 0.000705 m | 4.09e−12 m | 0.046921 m |
| 3263.589 → 3272.316 | 0.000178 / 0.000961 m | 7.79e−12 m | 0.120084 m |

During these turns the recorded native body root barely translated, while its map estimate changed by centimetres. Applying the before/after map←odom transforms to the same final odom point yielded the same respective 0.046921 m and 0.120084 m correction magnitudes. This identifies where the reconstructed map-position change appears; it does not establish which AMCL observations or model caused it. The quantities describe Gazebo root poses, not physical hardware measurement accuracy or person localization accuracy.

Every one of the 46 logged local scan observations and 46 nested full-range observations reproduced exactly (zero mismatches, tolerance 1e−12). All were healthy in both domains; local support was 80–130, local P90 at most 0.180 m, and full sensor P90 at most 0.330 m. The mission recorded zero scan localization recoveries. Thus this particular run does not exhibit the earlier trials' full-range residual rejection. Across these 46 logged source pairs, maximum native/map base XY discrepancy was 0.171400 m, yaw discrepancy 0.040848 rad and total body tilt 0.251996°. These sparse health samples are not an all-trajectory or person-accuracy certificate.

The source-image recorder automatically ended on this matching **failed** mission result and its declared tail. It recorded 474 empty detection arrays with exact same-stamp/frame RGB images, no drops, no budget exhaustion and `recording_only_pass=true`. All 474 PPM hashes were independently verified. Every credited source in all eight views joined its PPM: 29 credited image sources total. All 433 distinct `mission.processing` sources also joined, with none missing. The saved frames contain no positive detection boxes; recognition reliability, false negatives and positive confirmation are not established by this recording-integrity result.

The separately predeclared accepted-source safety v2 collector completed its 90 wall seconds with 7 sim seconds of warmup. It accepted 110 empty-array sources from 3087.900–3142.401 sim seconds: 32 during real turns and 78 stationary. It retained 14 warmup exclusions in its availability accounting. Accepted sources passed exact RGB/array headers, depth matching within 20 ms and image-time TF checks; source rate was 1.999963 Hz, latency median/P95/max 0.297/0.354/0.369 sim seconds. Its collector pass was true, but `b3_acceptance_gate_pass_claimed=false`, `production_no_fake_points_verified=false`, and no positive-box witness occurred. This window covers the first-stop turning cohort, not the later tight actions, full mission or B3 production acceptance. Previous v1 failures remain failures.

Raw evidence is retained under `/tmp/cse180-validation/20261202-position-spin-live01`. Commands used were `ruby /tmp/cse180-position-spin-live01-offline/driver.rb` and `ruby /tmp/cse180-position-spin-live01-offline/boundaries.rb`; these non-overwriting offline scripts invoked the existing CDR decoder, source-time pairing helper and prebuilt C++ DistanceField evaluator. Input/tool/output hashes, native/camera metadata and every credited PPM reference are in the evidence JSON. No ROS/Gazebo nodes, builds, Git operations, production mutations or truth input to production were performed by this analysis.

The next bounded experiment may test the separately declared AMCL range-domain candidate from an ordinary fresh world startup, while preserving all pose, source-time perception and completion gates. Its accuracy and mission outcomes require new evidence. Full mission, positive person validation, report, packaging/extraction and final acceptance remain outstanding.
