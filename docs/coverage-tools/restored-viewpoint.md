# Current 74-stop route: retain the broad view and restore the eastern certificate

Current coverage header SHA256:
`eef3f912a685eebd3a47612b3f5fe7a6c7d1c1579729643fd449b1acd422409b`.
The route retains every position, heading and gate from the
[broad73 predecessor](broad-viewpoint.md), then adds **stop 6 `(5.525,0.245)`,
first yaw π/4, ordinary xy gate 0.25 m**, between previous stops 5 and 6.
It has **74 stops/592 views**: 36 gates of 0.05 m, one of 0.03 m (stop 51),
and 37 of 0.25 m. Selection uses fixed map and collision geometry; person
locations are not selection or production inputs.

This is a geometric regression repair. Broad73 improved nominal visibility
but lost 44 sufficient continuous 2D certificates. The added ordinary view
restores all 44 while retaining the western broad view. Its exact nominal
map clearance is 1.695 m, giving a conservative entire-accepted-disk lower
bound of 1.445 m. Four-connected insertion costs 1.20 m. These are offline
map results, not Nav2 or motion observations.

The [annotated map](../assets/coverage-plan.png),
[asset record](../assets/coverage-route-assets-reproduction.json),
[aggregate checks](../assets/coverage-reproduction-checks.json) and
[75-row leg table](../assets/coverage-route-legs.csv) pin the current header.
The [broad73 archive](../assets/coverage-archive-baseline73-broad.json) and
[geometric archive](../assets/coverage-geometry-archive-baseline73-broad.json)
preserve old artifacts and old 44-loss/one-gain tables under their original hash.

| Actual offline check | Result |
|---|---|
| Native known-free centers | 1,418,796/1,422,292; **3496 misses/3.1464 m²** |
| Native reachable-safe centers | 1,156,916/1,156,916 |
| Nominal comparison with broad73 | zero gains and zero losses; gap CSVs identical |
| Coarse known-free/safe centers | 56,818/56,912 and 46,231/46,231 |
| Common-error finite probes | zero safe misses in all 27 scenarios |
| Fixed waypoint/heading finite probes | 46,231/46,231 safe targets at all 27 own-pose probes |
| Coarse sensitivity | 56,751–56,818/56,912; up to two goals below planning clearance |
| Existing coverage C++ tests | all 12 pass, unchanged expectations |
| Offline four-connected travel | 388.320 m before seed closure +0.780 m =389.100 m |
| Continuous 2D entire-cell certificates | 1,384,100/1,422,292 |
| Continuous comparison with broad73 | zero losses, 44 gains |
| Continuous 2D unproved cells | **38,192**, including 35,141 nominal-visible centers |

The [global record](../data/coverage-global-audit-restored74.json) preserves
the full known-free denominator and raw-table hashes. Its unproved-cell square
allocation is 34.3728 m²; this is an upper bound on the area left unproved by
this sufficient test, not a measured invisible area. The two native/coarse gap
tables and global unproved table have different scopes. None is a person miss
count. **Generic `full_coverage:false`; E7 pending.**

The [selected original-body regression](../data/coverage-restored74-subset-joint.json)
certifies all 226 prism and 203 box cells without subdivision. It reuses the
original tight73 3509-miss classification, rather than classifying all current
floor. Its zero residual is not a global body result. Current all-floor 3D,
full-body visual and ROI-depth coverage remain unproved. Historical upper-band
results keep their original route hashes. A clear upper band need not overlap
the detector box's central ROI.

The [validation-only source-body view](../data/geometry-restored74-view-validation.json)
tests declared source visual geometry at the added view; body coordinates stay
in [validation notes](../geometry-gap-validation.md). At that one orientation,
the source visual XY hull extruded over z 0.02–1.75 m passes continuous
calibrated framing and fixed-collision LOS for the 0.25 m disk, ±10° yaw,
camera z 0.20–0.30 m and residual rotation ≤2°. The 0.50 m stress disk and
0.03 m target-root square also pass. This conditional visual-envelope result
does not establish all body yaws, visible pixels, collision/visual enclosure,
actual rendered images, detector confidence, central-ROI valid depth, source-TF
agreement or recognition. No live fixture, route planning or mission PASS is
claimed in this unit.

## Reproduce offline

Use the fixed scene/map dependencies in the [global audit](global-cell-audit.md)
and [boundary README](../coverage-boundary-tools/README.md). From repository
root, create a fresh output directory. The following commands create the
global, selected-subset, view, finite-probe and C++ test inputs required by
the publisher; no ROS or workspace build is involved.

```bash
restored_run=/tmp/cse180-restored74-repro
mkdir -p "$restored_run"
ruby docs/coverage-boundary-tools/extract-scene.rb --output "$restored_run/scene.json"
ruby docs/coverage-tools/extract-body-fixtures.rb "$restored_run/bodies.json"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/global-floor-audit.cpp -o "$restored_run/global"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
 -Idocs/coverage-tools/baseline73-broad -Isearch/include \
 docs/coverage-tools/global-floor-audit.cpp -o "$restored_run/old-global-tool"
"$restored_run/global" "$restored_run/scene.json" \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 docs/assets/coverage-fine-gaps.csv "$restored_run/global-run" 0
"$restored_run/old-global-tool" "$restored_run/scene.json" \
 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 docs/assets/coverage-fine-gaps-baseline73-broad.csv "$restored_run/old-global" 0
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/joint-cell-proof.cpp -o "$restored_run/joint"
"$restored_run/joint" "$restored_run/scene.json" "$restored_run/bodies.json" \
 docs/assets/coverage-body-cell-classification.csv "$restored_run/subset" 10
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/broad-viewpoint-check.cpp -lqhullcpp -lqhull_r \
 -o "$restored_run/body-view-tool"
# Supply diagnostic body root/yaw from geometry-gap-validation.md, waypoint 6.
# See its pinned JSON for the exact visual OBJ; this is not a production input.
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/fixed-witness-audit.cpp -o "$restored_run/fixed"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
 docs/coverage-tools/pose-counterexamples.cpp -o "$restored_run/common"
"$restored_run/fixed" /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$restored_run/strong" > "$restored_run/strong.log"
"$restored_run/common" /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
 "$restored_run/common" > "$restored_run/common.log"
g++ -std=c++17 -O2 -Isearch/include search/test/test_coverage_plan.cpp \
 -lgtest -lgtest_main -pthread -o "$restored_run/tests"
"$restored_run/tests" --gtest_output=json:"$restored_run/coverage-tests.json"
```

Regenerate map/native/sensitivity assets using the coverage-plan commands,
then `route-assets-record.rb` with baseline suffix `baseline73-broad`.
Run the validation-body command in its notes to populate `body-view`, then:

```bash
ruby docs/coverage-tools/publish-restored74-audit.rb "$restored_run" \
 "$restored_run/old-global" "$restored_run/subset" \
 "$restored_run/body-view" "$restored_run/scene.json"
```

Generated full native/global CSVs remain outside Git. Publishers record
component hashes; these are not a live runtime identity or acceptance result.
