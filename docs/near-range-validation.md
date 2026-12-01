# Additional near-range validation (December 1, 2026 UTC)

This is a preregistered extension of the milestone 3 range experiment, not a
mission result. The existing 2.058 m failures remain in the baseline evidence.
Production receives only RGB/depth, calibration and legitimate map TF. Target
placement and native simulator poses below are independent validation fixtures.

Before collecting these images, the numerical criterion is fixed at at least
8/10 distinct processed source images recognized and at least 8/10 actual
search observations within 0.5 m of the fixture, with a confirmed track from
two distinct images. A valid localization also needs the existing 25-pixel /
25% central-ROI support and matched depth/image-time TF. Keep both confidence
thresholds at 0.5, one CPU thread, requested inference size 640 and cap 2 Hz.

The robot stays stationary at its legitimate course launch pose. Temporarily
place the standing validation model on the clear aisle about 2.6 m ahead of
the camera, then test frontal, side and rear aspects. Collect ten processed
images per trial after the existing bounded warmup, with three repeated
trials per aspect before crediting any new planning bound. Record actual
camera/target poses and source snapshots with measure-trial.sh. This does not
assume that the proposed distance will pass, and failures cannot be removed
from the results. Restore and independently verify the original target pose
before any default-world mission.

Validation-only fixture: target model "Person 1 - Standing", x=2.12, y=-18.75,
z=0. Frontal yaw=-pi/2, side yaw=0, rear yaw=pi/2. The other default person
stays at its original pose. Commands and actual outcomes will be appended.

## Observed results and process-audit correction

Collected **13 complete trials / 130 distinct processed source images**. The
initial front a/b/c and side a trials ran while an older stationary search
process (PID 32237) was also present. Those 40 images are retained as
supplementary evidence, with a setup warning in the
[per-trial CSV](data/near-range-trials.csv). They do not establish a single
search publisher or stable RViz markers. Both processes were stationary; this
was a process-cleanup problem, not a robot movement experiment.

After stopping that older process, repeat frontal trials d/e/f and side d
were collected. The selected boundary batch is **front d/e/f, side b/c/d,
rear a/b/c: nine trials / 90 distinct images**. Every trial recognized the
target in **10/10** and had **10/10 actual search observations within 0.5 m**.
The table uses the current node's `setup-logs/final/range-search.log`, joined
to the helper and detector by exact `source_ns`. The helper's independent
projection replay was not substituted for actual search acceptance.

| Aspect and selected trials | Recognized / actual usable | Confidence | Actual search horizontal error | Valid central ROI pixels |
| --- | ---: | ---: | ---: | ---: |
| Frontal d/e/f | 30/30 / 30/30 | 0.898211 | 0.088752 m | 1,721 / 1,752 |
| Side b/c/d | 30/30 / 30/30 | 0.596360 | 0.123600 m | 1,491 / 1,491 |
| Rear a/b/c | 30/30 / 30/30 | 0.875694 | 0.066068 m | 1,569 / 1,606 |

Scores, boxes and per-image positions repeated within these static conditions.
They are correlated observations, not 90 independent random scene trials or
a statistical reliability guarantee. Actual search coordinates in the log
are rounded to 0.001 m; the errors above are computed from those logged
coordinates. All 13 trials, including the four supplementary trials, met the
numerical per-image criterion; only the nine post-cleanup trials supply the
three-repeats-per-aspect boundary batch.

The new localizer's first target observation at source **279.900 s** had
`id=0 images=1 confirmed=no`; source **280.401 s** had
`id=0 images=2 confirmed=yes`. It continued as one logged ID across the
range session. Tracks were **not reset between trials**: each selected trial
added ten distinct source observations to the already confirmed track. This
is confirmation and ID evidence from the selected localizer's log, not a
claim of a new confirmation on every trial's second image or a separate
observed marker-publisher test.

Across all 130 trial images:

- Every source RGB header was retained, every box header matched, and every
  matched depth delta was **0.000 s**.
- Actual search support counts matched the helper's central-ROI counts and
  exceeded both the 25-pixel and 25% support requirements.
- Every actual source-correlated localization was accepted and accurate;
  there were **zero source-tagged rejections inside these trial windows**.
- The wider range session retained **five unavailable-image-time-TF startup
  rejections and four unmatched-depth rejections outside the trial windows**.
  They remain recorded in the raw log and audit JSON; they were not erased
  or converted to successful localizations.
- Native before/after robot poses had **0.0 m xy displacement** and no yaw
  change in every trial. No truth-seeded robot initialization was used for
  this batch; the robot retained its legitimate course launch localization.

## Actual geometry and visual condition

The measured map-TF camera-to-target horizontal distance is **2.609600 m**.
Independently composing the native Gazebo model pose with its recorded
camera-link extrinsic gives **2.610650 m**. The approximately 1.05 mm
difference comes from the physical base pitch and mount, rather than a
material range disagreement. The native bearing is **+0.04457°**; the model
aspects are frontal **-0.00106°**, side **-90.00106°**, rear **179.99894°**.
The production localizer still uses legitimate map TF, not this native pose.

The 26 exact-source first/last snapshots have three distinct SHA256s, one per
aspect. All three distinct images were visually inspected; every other saved
snapshot is byte-identical to one of those inspected images. Each shows one
standing person with shelves behind them. There is **no shelf occlusion**, but
the head is slightly cropped at the top of the image in all three aspects;
torso, legs and feet are visible. Do not describe these as uncropped full-body
views. No additional/unassociated person boxes were present in the 130 arrays,
and no false person box was observed in the inspected source snapshots. This
is scoped evidence, not an unknown-scene false-positive-rate guarantee.

| Aspect | SHA256 of both saved snapshots in each trial |
| --- | --- |
| Frontal | `f6d1890da3b7cfc14604012917bacede7b10d4e28f3ed08f2a29aded21b7fb23` |
| Side | `77b7d21a53a9637615432f737532f74f8acad5e81827bbeef7ca04c792d48144` |
| Rear | `270e1dc9730d941f98073327e50b7394b791e1e1b120b7a28a9f12fb3de446df` |

The unsaved intermediate RGB pixels were not individually inspected. Their
recorded source headers, boxes, scores and support were checked. Repeated
snapshot content and static-scene detections must not be presented as diverse
independent images.

## Model, timing and chosen bound

Every selected source matched an actual detector `PERFORMANCE` record with
the same frame, box count and confidence values. Measured settings remained
YOLOv8n, Ultralytics **8.3.228**, CPU **one actual thread**, confidence **0.5**
in detector/search/helper, requested inference size **640**, source
**320 × 240 rgb8**, and actual **[1,3,480,640] FP32** inference. Weights SHA256:
`f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36`.
Depth was `32FC1` in the verified meter-valued camera contract.

| Selected 90-image batch measurement | Minimum | Median | 95th percentile | Maximum |
| --- | ---: | ---: | ---: | ---: |
| Independent source-to-arrival age, simulated seconds | 0.174 | 0.303 | 0.363 | 0.444 |
| Actual prediction time, wall milliseconds | 174.439 | 239.188 | 356.075 | 420.829 |

Each trial measured **2.000 processed images per simulated second**; per-trial
wall processing rates were **1.3963–1.8249 Hz**. These are stationary loaded-
container measurements, not a promise of sustained full-mission throughput.
The detector's local clock-age diagnostic can lag during synchronous inference;
the timing table uses the independent C++ collector's arrival age instead.

The repeated observed success near 2.611 m supports a **conditional 2.7 m
minimum planning radius**, rounded upward by about 0.089 m. It does not prove
that every closer distance works. The original **2.058 m front/side/rear
0/10 failures remain valid** in [detector-range.md](detector-range.md).
No algorithmic confidence, ROI-support or image-time-TF requirement was
loosened to obtain this result.

These near trials are almost on-axis. A radial target at 2.7 m and 22.5°
from the camera's heading has optical depth only about 2.494 m, below the
new tested axial condition; vertical cropping can therefore differ. The
current batch does **not** establish 2.7 m performance across the entire
camera sector. A revised coverage analysis must disclose that limitation,
also enforce a supported optical-depth bound, or obtain additional near
off-axis measurements before crediting those rays. The conditional maximum
range and shelf-occlusion limitations remain as previously measured.

## Reproduction and evidence

Use the established environment and one detector/search instance, with both
thresholds at 0.5. Start a new raw-log directory and confirm there are no
leftover search/teleop processes before collecting trials. Preserve source
identity/build commands separately; use new trial labels rather than
overwriting the December 1 observations.

```bash
source scripts/ros-env.bash
ros2 run detector detector --ros-args -p use_sim_time:=true \
  -p confidence_threshold:=0.5 -p cpu_threads:=1 -p inference_size:=640 \
  -p max_rate_hz:=2.0 -p log_performance:=true
# Separate terminal, saving stdout to a new range-search log:
ros2 run search search --ros-args -p use_sim_time:=true \
  -p mission_mode:=perception -p min_confidence:=0.5 -p log_measurements:=true
```

Only the independent Gazebo fixture changes the target model pose. For the
frontal fixture, the actually used placement command was:

```bash
gz service -s /world/warehouse/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 --req \
  'name:"Person 1 - Standing", position:{x:2.12,y:-18.75,z:0}, orientation:{z:-0.7071067811865475,w:0.7071067811865476}'
bash scripts/measure-trial.sh dec01_near26_front_d \
  'Person 1 - Standing' 2.12 -18.75 -1.5707963267948966 0.5 10
```

The same wrapper was run for front e/f. Side b/c/d used yaw 0 and quaternion
`z=0,w=1`; rear a/b/c used yaw π/2 and quaternion
`z=0.7071067811865475,w=0.7071067811865476`. Each trial used at least 10 wall
seconds and 7 simulated seconds warmup, then ten distinct processed images.
The wrapper saved source snapshots, thresholds and native before/after poses.

Recreate this source-correlated offline audit without reading old Gazebo
epochs or overwriting the original milestone 3 summaries:

```bash
ruby scripts/summarize-near-trials.rb
# Optional explicit paths:
ruby scripts/summarize-near-trials.rb \
  --search-log setup-logs/final/range-search.log \
  --detector-log setup-logs/final/detector.log \
  --json setup-logs/final/near-range-audit/summary.json \
  --csv docs/data/near-range-trials.csv
```

The script reads only `dec01_near26_*`, checks exact timestamps against the
new search/detector logs, and requires all nine selected repeated trials for
exit zero. It retains the four setup-warning trials, unmatched/rejected
source records, measured settings and source-image hashes. It does not read
the older `setup-logs/milestone3/search*.log` files, whose timestamps could
collide after a simulator restart. Its saved matched-performance-record hash
remains auditable even while the wider detector log continues appending.

The fixture's exit trap restored the default target. Native proof at
`setup-logs/final/default-world-restored-after-near.json` records the standing
model at **(1,-1,0), yaw 1.57** and the unchanged walking model at
**(-12,15,0), yaw 0**. These values remain validation-only. Raw logs, poses,
source snapshots and the full audit JSON stay under ignored `setup-logs/`;
the concise CSV and this record are tracked. This experiment is not an
autonomous search, unknown-person test or home-return result.
