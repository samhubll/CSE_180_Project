# Added-person source placement review

The three locked added-person fixtures are nonpenetrating at their exact
source poses against the fixed warehouse collision geometry. This is an
offline setup check; actual placement, rendered visibility, recognition,
central-ROI depth, person accuracy and full-mission success remain unverified.
Production never reads these validation positions or expected counts.

| Locked fixture | Source root `(x,y,z)`, yaw rad | Nearest primitive separation bound, m |
| --- | --- | ---: |
| Ordinary | `(-5,-9,0)`, `0` | 1.609017 |
| Partial occlusion | `(-5.85,9.8,0)`, `0` | **0.009014936** |
| Weak pocket | `(-13.7,-10.45,0)`, `1.57` | 3.350724 |

Each uses the pinned original MaleVisitorOnPhone collision OBJ: a convex
8-vertex, 6-quad body. The source SDF, visual, phone, materials and dimensions
are preserved. The fixed scene contains 40 boxes, four vertical cylinders,
3,192 warehouse mesh triangles and 19 closed mesh components. Convex
separating-axis checks separate every body from every primitive; cylinders
use conservative enclosing boxes. No warehouse triangle AABB intersects any
entire body AABB, and two independent closed-mesh ray tests reject containment
inside a wall solid. Ground contact at z0 is allowed.

The table reports normalized separating-axis projection bounds for primitive
pairs, not measured Euclidean nearest distances or distances to every mesh
wall. Results apply only to these exact source bodies, roots and yaws. They do
not certify a complete root cell, a yaw interval, arbitrary human sizes or
rendered silhouettes. Ten synthetic geometry checks, compilation and the
three-case offline analysis passed; all 24 frozen artifact hashes were checked.

The partial fixture is only **9.015 mm** clear of
`shelf_big_3/shelf_big_chassi_collision` on the separating axis. The helper's
ordinary ±1 cm position window, plus yaw tolerance, is wider than this margin.
Re-evaluate the source body using the **actual native root and quaternion**
after insertion. A create acknowledgment or generic pose-tolerance pass is
insufficient to establish this setup's nonpenetration.

Its required camera condition also remains separate: an actual planned-view
source image must show the full head and contiguous upper torso while a named
shelf hides part of the lower body. A fully hidden, fully unobscured or
interpenetrating setup cannot be relabeled a successful partial-occlusion
case. Keep failed setup evidence and the original locked definitions.

The frozen helper can be reproduced with C++17/nlohmann headers and the pinned
cached course assets. Use a new output directory; these commands send no ROS
or Gazebo request:

```bash
b=/tmp/cse180-required-added-body-check-20261202
g++ -std=c++17 -O1 "$b/check.cpp" -o /tmp/NEW_added_body_check
/tmp/NEW_added_body_check --self-test
/tmp/NEW_added_body_check /tmp/cse180-boundary-packaged/source-world-scene.json \
  /tmp/NEW_added_body_results
```

[The evidence JSON](data/added-person-placement-review-20261202.json) pins the
source models, fixed geometry, locked catalog, helper, result and observed
checks. No catalog, waypoint, production source, simulator or acceptance gate
was changed by this review.
