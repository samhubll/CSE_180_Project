# Northwest viewpoint diagnostic

This protocol was fixed before the new diagnostic's camera results. It does
not change the production 74-stop route or establish full coverage.

The production parent is
`a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`.
The privately compiled C++ variant is
`e57fb8a43fe23562412ff718834a2e56304d10d3723f7a3d08b9b60bb4c716ba`.
It appends one point, `(-10.9, 24.0)`, with an ordinary 0.25 m arrival gate
and first heading zero. It runs all eight regular 45-degree headings regardless
of detections, requiring 20 distinct processed source images and 10 simulated
seconds per heading after the usual 0.5-second settling interval. The private
binary refuses full mode. The production perception, image-time TF, depth
matching, confidence, merging, action, home and stop gates are preserved.

The coordinate comes from a previously generated fixed-map lattice candidate
and residual floor cells. Known people did not select the coordinate or
headings. Nominal map clearance is 1.16 m; subtracting the 0.25 m arrival disk
and an assumed additional 0.20 m translation reserve leaves 0.71 m. These are
map bounds, not achieved navigation measurements. The historical candidate's
residual-midpoint aiming heading is discarded. Its old visibility certificates
do not transfer to the new regular headings.

Only after choosing the point, a separate validation projected the private
fixture's source mesh from that viewpoint. Nominal heading seven frames the
mesh and has clear trunk-axis rays through the source collision-box model.
Some perturbed cases remain blocked. This supports performing a live test;
it proves neither actual rendered visibility nor reliable recognition.

The preceding [Stop38 test](e7-north-stop38-visibility-20261203.md) remains a
miss with wrapper exit 124. Its shelf-depth evidence, missing immediate stop
receipt and nine return-trip detections are retained. A supervisor correction
requires a matching current terminal result and successful capture metadata
before allowing a retiring capture process, then still requires fresh stopped
odometry, recorder closure and actual restoration of all seven parameters.
Eight pure predicate cases passed; this run tests its actual behavior.

The isolated Release build and 261 policy checks passed. Reversing the private
delta recovers all 17 parent compile inputs and all 73 identity inputs.
Fresh Gazebo world readback found the same 25 fixed includes and poses,
unchanged normal physics, default people and private fixture pose.

The predeclared positive criterion is at least two distinct real source images
supporting one confirmed fixture track within 0.5 m horizontal truth error,
with no extra confirmed track. Report all eight headings, empty and nonempty
arrays, confidences, central-ROI support, exact image/depth/TF joins, accepted
localizations and rejections. Independently compare map and native poses.
An empty completed view is valid scan evidence, but cannot pass the positive
person criterion. Offline replay cannot replace actual Search acceptance.

Reproduction on the reviewed continuing Gazebo world:

```bash
bash /tmp/cse180-e7-north-run-v8-20261203/run.sh \
  --root-reviewed-e7-female \
  /tmp/cse180-validation/20261203-e7-nw-a956-01 \
  /tmp/cse180-e7-nw-a956-review-20261203/root-review.json
```

The harness uses simulated time, one motion owner, a 1800-second wall bound
and 120-second cleanup grace. It records 14 raw topics, exact-source RGB PPMs,
and independent native poses. Closed-bag analysis must first establish that
all writers exited and no writable bag descriptor remains.

Frozen preparation manifests (SHA-256):

- Geometry: `ba67d72bafbe03bc85822bbd8a50775e0a70836c8de4af14b892119b5b405050`.
- Private build: `639c9e606611132559fa27c94e70e8fdb82259d5de2be6e4af9ac959b7c23f33`.
- Harness: `7f05d600196a733b8f6c79a0c94cc229d321e7226dd9e07c790f6fdf43f1d3d6`.
- Fixture-body prediction, validation only:
  `f8460fbd5a8437bdd0fcd56cf05fffdd0a56e9eacb5bf68c604a344fe8dfa82c`.

Actual execution and positive-person scoring are pending at this record's
creation. Production adoption requires measured results and recomputed
coverage/path evidence; this protocol grants no acceptance PASS.
