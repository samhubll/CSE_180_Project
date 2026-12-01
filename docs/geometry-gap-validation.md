# Proposed shelf-edge camera diagnostic — not yet run

The original nominal pixel prediction below belongs to the former tight73
stop 5. The current route uses broad stop 4; its separate
[geometry validation record](data/geometry-broad-viewpoint-validation.json)
and [audit](coverage-tools/broad-viewpoint.md) retain the current header hash.
The body pose remains validation metadata, never production input. Neither
prediction is actual RGB/depth/detector evidence; the live diagnostic is still
unrun.

These are independent validation notes, never production navigation or detector
inputs. No fixture was spawned and no camera measurement, recognition or usable
localization result is claimed here. Required scenario definitions stay locked.

The geometry counterexample is the standing source model at root
**(-0.835,-4.075,0), yaw 0**. An exact convex-body/static-surface separation
check found a minimum separation lower bound of **1.418 mm**; the origin was
outside all fixed solids. This is a very narrow source-model placement, not a
universal body radius or a claim about a later simulator fixture. Four nearby
candidate roots around (-0.838,-4.045) yielded no verified free placement in the
sampled -12° to +2° yaw interval; that finite negative test does not prove
all-yaw impossibility.

The viewpoint was independently selected from fixed warehouse geometry before
any actual placement: current **stop 5**, base **(5.525,0.245)**, heading **5**
(225°). Using the source visual OBJ, nominal pitch 0, camera map height
0.24353 m and the recorded 320×240 intrinsics predicts a box approximately
**u=193.535–206.558, v=76.195–127.327**. Its central half is
**u=196.791–203.302, v=88.978–114.544**. All 147 mesh vertices falling in that
predicted region have clear fixed-collision rays; 1,170/1,289 total and
967/1,019 upper-body vertices have clear rays. These are vertex counts, **not
visible pixel counts or valid depth support**. Person self-occlusion, actual
visual meshes, exact source-time camera TF, actual detector boxes and registered
depth must be observed. A root-column shadow can coexist with visible upper
body; no person miss follows merely from a point-ray failure.

The [prediction JSON](data/geometry-shelf-edge-camera-prediction.json) labels
all values as diagnostic predictions and pins the source visual mesh. Raw
exploration, code, triangle-separation and projection records remain in
`/tmp/cse180-joint-cells/` and `/tmp/cse180-body-occupancy/candidate/`.

For a later actual test, independently verify the spawned pose and nonpenetration,
source-image body visibility and shelf occlusion; preserve source images,
detections/confidences, matched depth/ROI support, rejection reasons, exact-time
TF and one-to-one localization errors. Do not infer those measurements from the
geometric prediction. `scenario-fixture.sh` reads new catalog entries dynamically,
so a separately declared diagnostic scenario can be added without changing the
production mission or fixture script. No catalog entry has been added here.

The later [global conditional 3D audit](coverage-tools/global-cell-audit.md)
also tests a separately declared 1.30–1.55 m height band. In this same
unexecuted nominal visual-mesh prediction, 335 mesh vertices lie in that band,
but only **3** lie in the predicted full-body box's central half. The earlier
1.05–1.30 m band contains 514 vertices, with 98 in that predicted central
half. These are mesh vertices, not pixels. Upper-band clearance therefore
cannot substitute for measured central-ROI depth support, and neither band
establishes actual YOLO box shape, recognition or localization. The fixture
and image/depth checks above remain unperformed.
