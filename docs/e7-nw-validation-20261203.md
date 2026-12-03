# Private northwest test: fixture missed, return failed, 2026-12-03

The geometry-selected northwest test collected all eight headings and160credited
source images, but **missed the private female fixture and failed its return**.
Its one confirmed track matched the default walking person. That legitimate
default track is not an extra detection or evidence for the private fixture.
E7, full missions and complete coverage remain unproved.

Production parent `a956b5b7…` retained its74-stop route. Private controller
`e57fb8a4…` appended only(-10.9,24), index74/private75, with yaw0 and eight
regular headings. The coordinate came from fixed scene/map/residual-floor
geometry before fixture scoring. No known person position selected or adjusted
the coordinate or scan phase. The private addition was not adopted into production.

| Actual result | Observation |
|---|---|
| Hold / capture driver | **Failed / exit1** |
| Collection | 8/8headings,20distinct sources each |
| Duration | 704.753wall /578.046simulated seconds |
| Return | `current_and_image_time_tf`; home unverified |
| Saved camera frames |1166:1059empty,107nonempty,107boxes |
| Credited boxes |40, at headings5and6; default walking person |
| Actual admitted observation sources |105; final trackID0,105observations |
| Default walking final XY error |0.258579m within fixed0.5m matching radius |
| Private fixture actual observation sources |**0**, both admitted and credited cohorts |
| Confirmed unmatched/duplicate tracks |0, scoring all three actual world truths |
| Maximum credited Native base XY/yaw error |0.231397m /0.011042rad |
| Independent post-terminal stopped capture |218samples over7.812sim seconds; pass |
| Seven-parameter restoration readback |**Unverified**, controller node not found |
| Raw recorder transport loss warning |**575messages**; not ignored |

Native, CameraV5, raw-recorder and stopped-capture exit receipts were zero;
Search/hold and the driver exited1. Cancellation-response and parameter-restoration
cleanup flags were false; the worker was reaped. The later independent stopped
capture began16.416sim seconds after the hold terminal. Separate raw odometry
also records84zero-twist samples during the first3sim seconds after terminal.
These stopped observations do not turn the failed return or cleanup into success.

Independent PID/start and writable-descriptor guards preceded the single copied
FILE-zstd conversion and readonly analysis. All1166captured PPM/header/raw-RGB/
raw-array joins passed, including all20heading7images. The recorder's575lost
messages remain a recording limitation; which messages/topics were missing is
unverified. Successful joins for the saved images do not prove a lossless trace.
All real boxes, confidences, clipped ROI/depth matches, image-time TF replays and
actual production admission/rejection records remain distinct in the data.

One-to-one scoring used all three actual saved world truths: both defaults and
the private fixture. ID0 matched `Person 2 - Walking`; the default standing
person and private female were unmatched. The confirmed walking track's105
actual source observations were from one consistent epoch. The private fixture
had neither a matched confirmed track nor two distinct accepted sources within
0.5m. The geometric matching radius is separate from detector confidence.
Actual RViz/marker-stream proof is not claimed by these text/track records.

## Closed heading7 confidence test

The actual physical camera-to-fixture root horizontal range at heading7 was
**4.909185m**, with optical horizontal bearing−0.140113rad (about−8.03degrees).
Model-root local camera azimuth was−0.557429rad; a semantic facing convention
was not inferred. Prior projected framing was not proof of rendered body visibility.
The saved image shows shelving and a narrow sliver at the projected region;
unobstructed body visibility and its fraction remain unmeasured.

![Actual first heading7 source image; no detector boxes](assets/e7-nw-heading7-20261203.png)

After closure, all20actual heading7PPMs were inferred separately at confidence
**0.5,0.3and0.1** using the same pinned YOLOv8n weights, CPU, one actual PyTorch
thread and requested size640. RGB-to-BGR conversion matched the detector's input
channels. Actual tensor shape was1×3×480×640, float32; source RGB was320×240.
Ultralytics was8.3.228 and PyTorch2.7.1+cpu. No live detector or Search parameter changed.

| Offline confidence | Images with person candidates /20 | Boxes / confidence samples | Prediction median /maximum |
|---|---:|---:|---:|
|0.5|**0/20**|0 /empty|151.836 /1275.215ms |
|0.3|**0/20**|0 /empty|139.459 /161.720ms |
|0.1|**0/20**|0 /empty|144.691 /152.339ms |

These are60actual prediction calls, not filtering one low-threshold output.
The first baseline call includes startup/warmup overhead. The20headers were
distinct but their saved pixels had **one unique hash**, so this is one static
appearance sequence, not20independent visual trials. No false candidate boxes
were emitted in this offline corpus; a false-positive rate was not measured.
Scores are post-NMS candidates down to0.1, not raw model-head logits. There is
no evidence here for lowering confidence, live localization below0.5, a new
recognition range or general reliability. All107whole-run boxes were not
individually assigned visual labels merely from their coordinates.

## Return TF and cleanup limitation

Recorded `map→odom` ends at source3879.301s, receipt3878.400s, while `odom→base_link`
and odometry continue at36ms spacing near failure. The scan3879.402s waited for
source TF,101ms beyond that recorded map horizon. At finalizing3879.963s the
recorded latest-common age is662ms, above the unchanged300ms current-pose gate.
This agrees with an unavailable fresh map-TF chain. Recorder loss means raw
absence alone cannot establish every packet in Search's cache or why broadcasts
stopped. A later old-world lifecycle heartbeat shutdown and a host wall-clock
jump were observed separately; neither is established as the cause of this failure.

The [data packet](data/e7-nw-validation-20261203.json) retains original failures,
all-three-body scoring, confidence/source records, exact image provenance,
post-terminal stop/readback evidence and frozen artifact hashes. Raw bags and
private analysis remain outside Git. The earlier failed Stop38 harness and8a
repetition remain failed. The next task is a separately validated alternative
aperture and resolution of return/cleanup failures; no75-stop full-route or
complete-coverage result follows from this private test.
