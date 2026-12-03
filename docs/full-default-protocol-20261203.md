# First independent full default-route attempt

This is an **active attempt, not a successful result**. Source identity is
`a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`:
the unchanged74-stop/592-view C++ route and confidence0.5 in detector/Search.
The recording owner started at09:19UTC on3December2026. The robot records its
actual localized home before movement; this run recorded approximately
(0.695384,-16.132243,yaw−0.024152), after legitimate earlier fault/recovery
motion. It did not substitute the route's nominal seed as home.

Before launch, the four basic fault cases closed with passing strict guards.
Current default people and fixed scene, absence of owned private fixtures,
normal physics, actual source/RSP geometry, one normal launch prior, loaded
stable goal checker, all seven parameter values and stopped odometry were
reviewed. The current stationary probe passed all six A4 conditions while
retaining its actual overall failure from startup historical-TF rejections.
These snapshots do not certify moving source correctness or the full mission.

The full driver requires the entire normal route:0.5simulated-second settling,
2.0-second dwell, two distinct eligible source images per view, actual pose/
heading/stopped gates, bounded actions/retries, delayed-image finalization and
return to the recorded home within0.25m/0.10rad. Empty arrays can earn scan
credit and create no people. Known default people are used only by independent
validation; finding an expected count cannot end the route.

Recording includes14 raw topics with FILE-zstd compression, independent
NativeV2 poses, CameraV5 exact-source positive RGB images and a representative
1800-wall-second SourceHistoryV2 cohort. The latter may complete normally while
the longer mission continues. It is not whole-run or positive-point proof by
itself. The maximum supervised collection is six active wall hours. Actual
post-terminal10-wall-second stopped odometry, an independent exact-seven
controller readback and owned-process closure are mandatory. All failed and
partial results must remain failed or unverified.

The reviewed driver also fixes the earlier recorder-retirement race: only an
actual zero-exit native/camera collector with matching current terminal result,
source, paths and complete metadata can precede bounded35-second mission-owner
retirement. A premature raw recorder remains fatal. Pure predicate tests cover
that exception; the full runtime is still being tested.

The actual launch was:

```bash
bash scripts/owned-session.sh \
  /tmp/cse180-validation/20261203-full-default74-independent-a956-01-driver-owner -- \
  bash /tmp/cse180-full-default-independent-v13-a956-20261203/runner/run.sh \
  --root-reviewed-gazebo-full-default-independent \
  /tmp/cse180-validation/20261203-full-default74-independent-a956-01 \
  /tmp/cse180-validation/20261202-amcl-lfp-proposal-mission-01/trial-01/mission.json \
  /tmp/cse180-validation/20261203-a956-resumed-world-01/detector-owner \
  /tmp/cse180-full-default-independent-v13-a956-20261203/root-reviewed.json
```

Use new paths and new actual context reviews for a repeat. The approved review
SHA256 is `1c035929e0781dc6b6578365e6412b64cd1e8594d51ceeb2dc49cbdfe63aeb0e`.
Progress is append-only `progress.jsonl`; only final closed evidence, independent
source/native checks and one-to-one scoring can establish success. Never read
active SQLite: prove actual exits, PID/start retirement and no writable bag
file descriptors before copied decompression and offline analysis.

The required unknown-person/second-start full scenario, positive-input faults,
obstacle/close-pair checks, unresolved coverage, report and final archive remain
separate. E7 is still failed or pending; independence of this collection does
not bypass any final acceptance gate. The current recorded matrix is9/34PASS,
25required gates not passed. Actual final run outcome is pending.
