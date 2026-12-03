# Two private E7 placements: source-collision eligibility only

Both proposed EXACT source-model placements are nonpenetrating against the
frozen fixed warehouse collision geometry. They are eligible for root's
subsequent live setup review. This is not live insertion, camera visibility,
recognition, usable central depth, localization, reachability or E7 PASS.
No fixture/default/robot was changed and no ROS/Gazebo API was called.

| Exact case | Collision-body world bounds, m | Fixed-source result |
|---|---|---|
| `casual_female` root `(-7.045,21.095,0)`, yaw177.5° | x[-7.431835523,-6.658164477], y[20.913581676,21.276418324], z[0.015,1.785] | All40 boxes and4 conservative cylinder enclosures separated. Nearest primitive is `shelf_1/shelf_chassi_collision`: a normalized separating-axis projection gap **0.02884145384m**. This is a certified separation lower bound, not a reported Euclidean nearest-distance measurement. |
| `MaleVisitorOnPhone` root `(14.465,9.995,0)`, yaw0 | x[14.351418,14.805983], y[9.695995,10.197216], z[0,1.745403] | All primitive tests separated. Nearest primitive's separating gap **1.85098287392m** to `shelf_big_3/shelf_big_chassi_collision`. The east warehouse wall starts at x14.949999809, so this body is at least **0.144016809m** west of that wall's inner x extent. |

The female body is the exact SDF collision box (.76×.33×1.77, local center
z.9), not the rolled visual mesh or a generic person radius. Its visual
roll.04/z.02 is irrelevant to the collision box and remains unchanged.
The male is the actual eight-vertex/six-quad closed convex collision OBJ,
with its slanted sides, not just its enclosing XY rectangle. Its separate
visual/phone is not a replacement collision model. The helper validates
closed edge incidence and face-plane convexity before using those vertices.

The frozen scene has **44 primitives**, **3,192 warehouse STL triangles**
and **19 closed connected mesh components**. For BOTH bodies, no warehouse
triangle AABB overlaps the complete body AABB. Thus no mesh surface can
intersect either body. Two different ray directions also classify each
body's interior point outside the union of closed mesh components, excluding
whole-body containment inside a wall solid. There were zero mesh-contact or
positive-interior triangle witnesses. No uncertain concave mesh was silently
replaced by a convex hull to certify free placement.

The installed world has a separate ground-plane normal(0,0,1), pose0. No
collision-body vertex is below z0. Male contact at z0 is allowed; the female
box starts15mm above it. This says nothing about dynamic support/contact
stability or a static body's visual feet placement. Ground contact is not
counted as illegal body penetration.

## Method and exact scope

`check.cpp` reuses the existing frozen geometry/body loaders and their rigid
transform convention. Primitive checks use full 3D separating-axis tests:
all face normals and cross-products of vertex-pair directions (a superset
of required convex edge axes). A positive normalized projection gap proves
disjoint convex bodies. All vertical cylinders are conservatively enclosed
in their oriented diameter×diameter×length boxes; separation from those boxes
also separates the exact cylinders. Unknown cylinder tilt would throw.

The source bodies and fixed transforms are used exactly at the selected
root/yaw/z, with no pose-error cell inflation or model-size substitution.
The imported STL is float source data transformed as declared by the fixed
SDF; this is an offline double-precision calculation, not exact rational
arithmetic or proof that runtime world transforms remain unchanged. Root
must compare the actual current world/native identities before insertion.
All reported gaps are many orders above the1e-9m separation tolerance.

There is **no collision-based exclusion** of these exact selected setups.
Do not remove either point from the reachable/open-area residual on that
basis. Conversely, these two pointwise tests do not certify an entire
0.03m root cell, the female175–180deg yaw interval, neighboring poses,
other models, generic humans or any remaining coverage region. No route
change or coverage-area reclassification follows from this eligibility
check. The female's small margin especially warrants preserving the actual
placement/native-pose checks before interpreting camera evidence.

## Reproduction and observed checks

```bash
g++ -std=c++17 -O1 /tmp/cse180-e7-placement-collision-20261202/check.cpp \
  -o /tmp/cse180-e7-placement-collision-20261202/check
/tmp/cse180-e7-placement-collision-20261202/check --self-test
/tmp/cse180-e7-placement-collision-20261202/check \
  /tmp/cse180-boundary-packaged/source-world-scene.json /tmp/NEW_e7_collision_result
```

The isolated compile exited0. Ten synthetic geometry checks passed for
separated/overlapping/touching and rotated boxes, a strict interior triangle,
legal floor-only contact, a distant triangle and broad-phase behavior.
The second actual two-point calculation reproduces the original JSON.
`manifest.json` pins the existing source geometry, SDFs/meshes, private
catalog/source-body pins, imported geometry code, binary, results and helper.
No full grid was rerun and no production/build/Git files were modified.
