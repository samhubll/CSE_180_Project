# Proposed shelf-edge camera diagnostic — not yet run

The original nominal pixel prediction below belongs to the former tight73
stop 5. The broad73 predecessor used broad stop 4; its separate
[geometry validation record](data/geometry-broad-viewpoint-validation.json)
and [audit](coverage-tools/broad-viewpoint.md) retain that historical header hash.
The current74 route retains broad stop 4 and adds ordinary stop 6; its
[separate validation](data/geometry-restored74-view-validation.json) pins
header `eef3f912a685eebd3a47612b3f5fe7a6c7d1c1579729643fd449b1acd422409b`.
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
any actual placement: former tight73 **stop 5**, base **(5.525,0.245)**, heading **5**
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

## Restored74 eastern geometry diagnostic, also not run live

The geometry-derived standing-prism roots **(8.495,4.055,0)** and
**(8.525,4.055,0)** at yaw **−π/2** have fixed-scene separation lower bounds
0.031418 m. Subtracting a complete native-cell translation radius
√2×0.015 m and the declared prism's maximum XY rotation displacement for
±1° leaves a positive 0.002289614 m bound. Thus both entire closed root
squares, for that orientation interval and source collider at ground z0,
are physically feasible in this fixed collision model. Their union is
x[8.480,8.540], y[4.040,4.070], area 0.0018 m². These are validation-body
placements, not measured people or universal human dimensions. The native
feasibility exploration remains outside Git; the published current view
certificate below uses the first root at the single yaw −π/2.

Current stop 6 was chosen using the fixed-map certificate-loss cluster,
independently of a simulator fixture. At its first heading π/4, the
[current visual-envelope result](data/geometry-restored74-view-validation.json)
reports clear swept fixed-collision LOS and calibrated framing for both
z[0.4,1.3] and z[0.02,1.75] at that first root/orientation. It tests source
XY disks 0.25 and 0.50 m, ±10° yaw, camera height[0.20,0.30], residual
rotation≤2°, and target-root half-squares 0 and0.015 m. All eight cases pass
both conditional geometry checks. All-body-yaw, actual ROI-depth and
recognition flags remain false. The two feasible body cells do not explain
all remaining global floor, and this result is not E7 PASS.

Reproduce this particular validation result after compiling the portable
checker and extracting the fixed scene as in the
[restored74 audit](coverage-tools/restored-viewpoint.md):

```bash
"$restored_run/body-view-tool" "$restored_run/scene.json" \
 /root/.gz/fuel/fuel.gazebosim.org/openrobotics/models/malevisitoronphone/2/meshes/MaleVisitorStatic.obj \
 "$restored_run/body-view" 8.495 4.055 -1.5707963267948966 6
```

The source visual OBJ hash is pinned in the result. No new fixture was
spawned, no required scoring scenario was edited, and no actual camera,
depth or recognition check was performed for this diagnostic. A later live
test still needs native model-pose/nonpenetration checks and the independent
image/depth/TF evidence described above.
