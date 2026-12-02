# Historical broad73 replacement: nominal improvement, explicit robust losses

This historical header SHA256 is
`ec604d31a2a2b1fe589a0e2278a8a895b48ea9981034e40b6fd591776a18c56b`.
Stop 4 is `(3.575,-4.0)`, first yaw π, ordinary xy gate 0.25 m. The former
stop 4 becomes 5; the former tight stop 5 `(5.525,.245)` is removed. The route
remains 73 stops/584 views; stops 1–3 and 6–73 are unchanged. This refinement
uses fixed warehouse/map geometry independently of actual person positions.
The [archived annotated map](../assets/coverage-plan-baseline73-broad.png),
[scoped asset record](../assets/coverage-route-assets-reproduction-baseline73-broad.json) and
[aggregate checks](../assets/coverage-reproduction-checks-baseline73-broad.json) pin the new header.

The current route is documented in [restored-viewpoint.md](restored-viewpoint.md).
Its 74th view restores these historical 44 certificate losses; this historical
record and its JSON hashes remain unchanged. To reproduce this predecessor
with the commands below, put `-Idocs/coverage-tools/baseline73-broad` before
`-Isearch/include` for each current-route compile and use the archived broad73
gap/sensitivity/map inputs. The old publisher overwrites current artifact names;
use an isolated source copy when reproducing this historical publication.

The prior tight 73 header and exact artifacts remain
`baseline73-shelfedge-xy03`; the [archive manifest](../assets/coverage-archive-baseline73-shelfedge-xy03.json)
pins the old header `d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a`.
Old body/global 3D JSONs are retained with their old hashes. They must not be
relabeled as current-route tests. The old clearance histogram was already
stale (3512 entries versus 3509 old native gaps); its bytes are preserved with
an explicit unverified provenance note, and the current histogram is rebuilt
from all 3496 current native gaps.

## Actual offline results

| Check | Current result |
|---|---|
| Native known-free center visibility | 1,418,796/1,422,292; 3496 misses/3.1464 m² |
| Native reachable-safe centers | 1,156,916/1,156,916 |
| Native comparison to tight 73 | 13 newly visible; zero formerly visible centers lost |
| Coarse known-free/safe centers | 56,818/56,912 and 46,231/46,231 |
| Common 27 safe probes | zero gaps in all 27 cases |
| Fixed waypoint/heading at all 27 own-pose probes | 46,231/46,231 safe targets |
| All-known-free coarse sensitivity | 56,751–56,818/56,912; two goals can fall below planning clearance |
| Existing coverage C++ checks | all 12 pass unchanged; no weakened expectations |
| Four-connected route including nominal seed closure | 387.900 m,1.080 m shorter than tight 73 |

The new stop has exact nominal clearance 1.395 m and accepted-disk lower bound
1.145 m. The route has 36 gates of 0.05 m, one of 0.03 m (stop 50), and 36 of 0.25 m.
The 74-row [leg table](../assets/coverage-route-legs-baseline73-broad.csv) includes the offline
ordering seed and closure. Grid legs are not Nav 2 paths or actual movement.
No new live planning or mission PASS is asserted here.

**Nominal no-loss is not robust no-loss.** The same global continuous 2D
method certifies 1,384,056 entire cells now, versus 1,384,099 under tight 73.
There are **44 lost certificates and one gained**, leaving **38,236 unproved
squares**, including 35,185 current nominal-visible centers. These are failures
of a sufficient continuous bound, not observations of missed people. The
[global comparison](../data/coverage-global-audit-broad73.json) retains input
hashes and raw-table hashes; the [loss table](../assets/coverage-continuous2d-certificate-losses-baseline73-broad.csv)
retains every loss. Losses lie atx 8.225–8.555, y 4.055–4.175 m, with exact map
clearance 0.045–0.171026 m, outside the 0.45 m robot-center component. They remain
in the full-floor denominator.

The source-body whole-cell/all-yaw audit proves collision throughout 33 of
those 44 squares for the prism and 42 for the box. **11 /2 remain nonexcluded.**
Nonexcluded does not prove a free placement; collision exclusions apply only
to those declared source bodies. No radius or fixture-size rule silently
removes generic floor. The current all-floor body/global 3D proof remains
unfinished. Neither unproved cells nor finite no-witness searches establish
inherent invisibility or continuous impossibility.

The original selected residual subset was rerun under the new header: all 226
prism and 203 box cells receive continuous 2D LOS certificates without
subdivision. Its [record](../data/coverage-broad73-subset-joint.json) explicitly
uses the same old 3509-miss classification as a regression set. That does not
certify every current cell, visual body framing, ROI depth or recognition.
Old global 3D upper-band residues 322/515 are historical, not new current results.

## Body/camera geometry validation is separate

The [validation notes](../geometry-gap-validation.md) retain the geometry-derived
body pose; it is supplied to the checker as validation data, never production
input. At that declared source-body orientation, the actual source visual XY
convex hull extruded throughz 0.02–1.75 m has clear swept collision-LOS and fits
the calibrated frustum for all accepted source positions/headings. The domain
isz 0.20–0.30 m, residual rotation≤2°, yaw error±10° and the ordinary 0.25 m disk.
A 0.50 m stress disk also passes, without changing the production gate. The
[portable C++ check](broad-viewpoint-check.cpp) retains both height-band cases
and failed full 0.03 m target-root-square expansion in the
[validation result](../data/geometry-broad-viewpoint-validation.json).

That target expansion includes body points penetrating the neighboring rack.
It cannot earn whole-cell/body-universal coverage merely because the central
body is feasible. Body orientation is fixed in this visual certificate; the
source collider's certified separation is only about 1.418 mm, so an actual
fixture needs precise native-pose and collision verification. Actual detector
boxes, RGB visibility, body/self occlusion, central-ROI depth support and
recognition remain unmeasured. Static collision surfaces are not proved to
contain all visual occluders. Map/virtual-TF agreement with physical rendering
also needs independent evidence. **E 7 stays pending; full_coverage:false.**

## Reproduce without ROS/Gazebo or a workspace build

Use the fixed assets/dependencies in the [global audit](global-cell-audit.md)
and [boundary README](../coverage-boundary-tools/README.md). Keep generated
files outside Git. The exact commands below assume repository root and the
fixed course map; use a fresh output directory.

```bash
broad_run=/tmp/cse180-broad-repro
mkdir -p "$broad_run/old-global"
ruby docs/coverage-boundary-tools/extract-scene.rb --output "$broad_run/scene.json"
ruby docs/coverage-tools/extract-body-fixtures.rb "$broad_run/bodies.json"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/global-floor-audit.cpp -o "$broad_run/global"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
 -Idocs/coverage-tools/baseline73-shelfedge-xy03 -Isearch/include \
 docs/coverage-tools/global-floor-audit.cpp -o "$broad_run/old-global-tool"
"$broad_run/global" "$broad_run/scene.json" \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 docs/assets/coverage-fine-gaps.csv "$broad_run/global-run" 0
"$broad_run/old-global-tool" "$broad_run/scene.json" \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 docs/assets/coverage-fine-gaps-baseline73-shelfedge-xy03.csv "$broad_run/old-global" 0
ruby docs/coverage-tools/compare-continuous-fans.rb \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$broad_run/old-global/unproved.csv" "$broad_run/global-run/unproved.csv" \
 "$broad_run/loss-body" "$broad_run"
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
 docs/coverage-tools/body-occupancy.cpp -o "$broad_run/body"
"$broad_run/body" --self-test
"$broad_run/body" "$broad_run/scene.json" "$broad_run/bodies.json" \
 "$broad_run/continuous-losses.csv" "$broad_run/loss-body" 0.021213203435596427
ruby docs/coverage-tools/compare-continuous-fans.rb \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$broad_run/old-global/unproved.csv" "$broad_run/global-run/unproved.csv" \
 "$broad_run/loss-body" "$broad_run"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/fixed-witness-audit.cpp -o "$broad_run/fixed"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/pose-counterexamples.cpp -o "$broad_run/common"
"$broad_run/fixed" /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$broad_run/strong" > "$broad_run/strong.log"
"$broad_run/common" /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$broad_run/common" > "$broad_run/common.log"
g++ -std=c++17 -O2 -Isearch/include search/test/test_coverage_plan.cpp \
 -lgtest -lgtest_main -pthread -o "$broad_run/tests"
"$broad_run/tests" --gtest_output=json:"$broad_run/coverage-tests.json"
```

Regenerate nominal/sensitivity/map assets with the coverage-plan commands and
`route-assets-record.rb`; rerun the joint subset with the current header and
old source-body classification as in its README. Build `broad-viewpoint-check.cpp`
with `-Isearch/include -lqhullcpp -lqhull_r`,then supply SCENE,VISUAL_OBJ,OUTDIR
and BODY_ROOT_X, BODY_ROOT_Y, BODY_YAW from the validation metadata. Finally:

```bash
ruby docs/coverage-tools/publish-broad-route-audit.rb "$broad_run" \
 "$broad_run/old-global" "$broad_run/subset" "$broad_run/body-view" "$broad_run/scene.json"
```

The publisher writes concise repository evidence only when all expected
components exist. Raw global/native/body tables remain outside Git. It records
component hashes, not a live runtime identity. Archived old JSONs are unchanged.
