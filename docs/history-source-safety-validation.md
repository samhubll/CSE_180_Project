# Live history-source safety v2, 2026-12-02

The new independent collector completed its predeclared 90-wall-second
capture, exit 0, with **110 accepted empty arrays and 14 warmup exclusions**.
Its observation/source-contract flags passed. **This is not B3 acceptance,
positive-box preservation, production point safety, person recognition,
localization accuracy or mission success.** The collector explicitly reports
`b3_acceptance_gate_pass_claimed:false`,
`production_no_fake_points_verified:false` and
`positive_box_header_witness_observed:false`.

Actual evidence directory:
`/tmp/cse180-validation/20261202-position-spin-live01/source-safety-v2-01`.
The [evidence JSON](data/history-source-safety-v2-validation-20261202.json)
hashes its predeclared protocol, actual driver, exit file, raw JSON/stdout,
collector source/binary, standalone build/check logs, archived v1 bytes and
unchanged historical failed cohorts. Production context was
`8d245bfe7bf56b760884ab49a72c17297bce6e738d6b03ce3166b297367ac94c`;
the independent collector has its own source identity.

## Actual observations

| Measurement | Observed result |
|---|---|
| Collection /total wall duration | 90.005820419 /91.005891007 s, including final drain |
| Warmup | 7 simulated s |
| Accepted source interval | 3087.900–3142.401 simulated s |
| Received-array outcomes | 124 =110 accepted +14 warmup exclusions |
| Accepted source-span /total-wall rate | 1.999963303 simulated Hz /1.208712961 wall Hz |
| Arrival-age minimum /median /P95 /maximum | 0.189 /0.297 /0.354 /0.369 simulated s |
| Maximum accepted final decision age | 0.369 simulated s |
| Accepted depth timestamp offsets | All 110 exactly zero |
| Post-warmup rejections /pending at finish | none /0 |
| Accepted/drop record overflow | 0 /0 |

All retained accepted rows have exact array/RGB stamps and frames, image-time
TF request and returned stamps matching their source, finite map/base/optical
poses and `latest_transform_used_for_acceptance:false`. Their source stamps
are distinct and increasing. Header mismatch, malformed array, invalid sensor
and invalid marker counters are zero. Accounting is complete; no pending
sources required final rejection.

The raw received-array availability fraction is **110/124 =0.887096774**;
`all_inputs_available:false` retains the 14 warmup exclusions.
`post_warmup_history_available:true` reports no post-warmup missing-history
rejection in this particular cohort. Neither fraction is person-detection
reliability, complete transport availability or proof of fault handling.

| Phase | Accepted arrays | Exposure, simulated /wall s | Arrays per exposure, simulated /wall Hz | Arrival median /P95 /max, simulated s |
|---|---:|---:|---:|---:|
| Turning | 32 | 20.358 /28.962858658 | 1.571863641 /1.104863314 | 0.306 /0.336 /0.354 |
| Stationary | 78 | 41.475 /59.808233734 | 1.880650995 /1.304168258 | 0.297 /0.354 /0.369 |

All 32 motion-classified sources were **in-place turning**, not translation:
maximum absolute angular speed was 0.599999999437 rad/s and maximum recorded
linear speed was about 6.9 ×10⁻¹² m/s. The motion criterion remains linear
speed >0.02 m/s or absolute angular speed >0.03 rad/s. Phase exposure rates
use active exposure; phase first-to-last source spans include intervening
other phases and must not be called sustained inference rates. The latest-TF
diagnostic differed from image-time yaw by up to 0.188365486 rad; that is a
hypothetical comparison, not person-position accuracy.

Retained high-water counts were **121 RGB headers, 121 depth headers,
334 odometry samples, one pending array, 110 accepted records and 14 dropped
records**, within the unchanged collector limits. Detector/search confidence
was 0.5/0.5; detector cap 2 simulated Hz, one CPU thread and inference size 640;
search depth tolerance 0.02 s and maximum detection age 5 s. All queried nodes
used simulated time. No model or tensor-shape measurement is inferred from
this collector's parameter query.

## Build, preservation and reproduction

The isolated configure/build/self-test exits were **0/0/0**; all **33** checks
passed before ROS initialization. The archived v1 source remains byte-exact,
SHA-256 `3429496cd612499283d5c0efb1b8720080c324866298cf7fc83973bac9b9e52c`.
The three original local-scan-live01 cohorts retain their prior hashes and
`pass:false` /`b3_motion_source_contract_pass:false`. This new run does not
relabel those observations.

Build commands and prospective requirements are in the
[v2 protocol guide](validation-tools/history-source-safety.md). The actual
hashed `run.sh` used `duration_wall_sec:=90.0`, `warmup_sim_sec:=7.0`,
`require_motion:=true`, simulated time, the predeclared production identity and
a NEW output path. To repeat, predeclare a new protocol and schedule, choose
new paths, keep real search/detector active through completion, and use:

```bash
source scripts/ros-env.bash
history_run=$(mktemp -d /tmp/cse180-history-v2-live-XXXXXXXX)
history_id=$(ruby scripts/acceptance-results.rb --identity)
/tmp/cse180-history-source-safety-v2/build/environment_history_probe --ros-args \
  -r __node:=history_v2_repeat -p use_sim_time:=true \
  -p duration_wall_sec:=90.0 -p warmup_sim_sec:=7.0 -p require_motion:=true \
  -p source_identity:="$history_id" -p output_path:="$history_run/source-poses.json" \
  > "$history_run/source-poses.log" 2>&1
printf '%s\n' "$?" > "$history_run/collector.exit"
```

Motion remains separately controlled inside Gazebo; this collector sends none.
These reproduction commands were documented, not rerun for this note.
The live cohort contains no positive boxes or post-warmup missing-history
rejections, so it cannot establish those branches. Translational-motion
perception, actual source-tagged production acceptance/rejection, real positive
headers and separate F4 fault evidence remain required for the broader claim.
