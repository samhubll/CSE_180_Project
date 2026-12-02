# Warehouse-domain review: E7 remains pending

The frozen 74-stop/592-view route still has **3,496 nominal native-map misses
(3.1464 m²)** and `full_coverage:false`. This review accounts for the ten
remaining exterior cells in one source-body subset. It does not establish
complete geometry, recognition, central-ROI depth support or execution.
[The record](data/coverage-domain-review.json) pins the actual helpers, source
assets and results; long raw tables remain outside Git for later packaging.

The existing nominal-gap join gives the following conditional accounting:

| Nominal subset | MaleVisitorOnPhone | casual_female |
| --- | ---: | ---: |
| Existing continuous 2D fixed-LOS certificate | 445 | 445 |
| Whole-cell/all-yaw collision with the declared source body | 3,041 | 3,051 |
| Outside source warehouse building, proved below | 10 | 0 |
| Total nominal misses, retained in the generic metric | 3,496 | 3,496 |

These are the two exact source collision classes, not arbitrary human sizes
or visual silhouettes. A 2D LOS certificate is not a detector/depth guarantee.
The [body method](coverage-tools/body-occupancy.md) includes the full 0.03 m
root cell and every yaw; it does not silently substitute center-only probes.

The new boundary proof transforms **all 3,192 triangles** of the actual
warehouse collision mesh through its source world pose. Its bounds are
x=[−15,15], y=[−25,25], z=[−0.001431084,12.498570824] m. All ten closed root
cells have y=[25.100,25.130], at least 0.100 m beyond the building mesh. Their
centers are y=25.115 and x=−7.105, −7.075, −7.015, −6.865, −6.835, −6.805,
−6.775, −6.745, −6.715, −6.685 m. This uses source geometry rather than an
arbitrary map crop. The separate world ground plane remains real; neither
its absence nor a SLAM labeling error is claimed. The exclusion concerns the
assignment's warehouse interior, not every outdoor ground location.

A stronger body-crossing check uses the source north wall. Its inner face has
two float coordinates, 24.949998856 and 24.950000763 m; outer y is 25 m.
The closed prism x=[−7.583512289,−6.206487711],
y=[24.962500572,24.987500191], z=[0,1.755403] has no triangle-AABB boundary
intersection. The mesh has 19 closed edge-connected components, and two
independent interior-ray tests agree. With no boundary crossing this connected
prism, the whole prism is solid wall. The convex source male has an interior
axis anchor (0,0,1.7), all-yaw invariant, with 0.041129282 m halfspace margin.
Its whole-cell/yaw body envelope fits the prism's XZ extent. Any body point
extending inward would connect to that exterior anchor through solid wall.
Thus a nonpenetrating modeled male rooted anywhere in these ten cells cannot
occupy the warehouse interior. This is conditional on that exact convex body,
ground z=0 and fixed scene, using floating arithmetic with stated margins.

**Twelve offline checks passed**, and an independent repeat produced an
identical result. The first attempt failed an exact inner-face precondition;
the actual two float planes were then retained and the conservative inboard
plane used. The failed source/log remain archived. No route, map denominator,
known person position, simulator or production source was changed.

The separate all-known-free continuous audit still leaves **38,192 unproved
cells**, including previously nominal-visible cells. Its global 3D, visual
occluder, body-yaw and central-ROI domains remain incomplete. No zero
unexplained open-area figure or E7 PASS follows from the nominal-subset table.
See the [current route audit](coverage-tools/restored-viewpoint.md) and its
historical/global links for those separate scopes.

Pending actual validation uses the independently geometry-selected northern
female and eastern male fixtures, with source collision eligibility rechecked
in the running world. Compare their existing planned views first; preserve all
empty/nonempty outcomes for up to 20 distinct processed images/30 wall seconds
per qualified stopped view. Capture real RGB, registered depth, CameraInfo,
image-time TF, confidence, ROI support/rejections and native scoring. The
current eastern view is **stop 56/index 55**, not the older stop-55 label.
These finite diagnostics, required full executions and native accuracy checks
remain pending; they cannot certify every cell/yaw by themselves.

Reproduce the frozen boundary unit without ROS or a project build (C++17 and
installed nlohmann JSON headers; cached source assets required):

```bash
b=/tmp/cse180-e7-north-boundary-20261202
g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic "$b/prove-v2.cpp" -o "$b/prove-v2"
nice -n15 "$b/prove-v2" /tmp/cse180-boundary-packaged/source-world-scene.json \
  /tmp/cse180-e7-review-20261202/nominal-unexcluded-MaleVisitorOnPhone.csv \
  /tmp/REPLACE_NEW_north_boundary_proof
```

The frozen `/tmp` bundle and referenced source assets must accompany the later
workspace archive; the repository JSON pins them but does not claim that raw
bundle is already packaged.
