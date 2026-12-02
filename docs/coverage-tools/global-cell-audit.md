# Global continuous geometry audit: E7 remains pending

This record is historical evidence for the former tight73 header
`d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a`
and its declared input subsets. Its JSON hashes and failed/unverified checks
remain unchanged. See the [current restored74 audit](restored-viewpoint.md) for the
replacement header, current nominal gaps and explicit continuous-certificate
losses. The old conditional 3D results are not relabeled as current evidence.

The earlier [joint-cell certificate](joint-cell-proof.md) addressed only cells
in the original **3,509 nominal native map misses**. It did not certify whole
cells or all accepted source poses at the other 1,418,783 nominally visible
centers. This audit checks that wider scope without changing the 73-stop
route, measured 2.7–8 m root-range profile, 2.611 m optical-depth minimum,
position gates, map denominator or production code. **Generic coverage remains
`full_coverage:false`, with 3.1581 m² nominal sampled gap area; E7 is pending.**

The [machine-readable record](../data/coverage-global-audit.json) retains source
hashes, counts, declared domains, tests and limitations. Raw per-cell output
stays outside Git; the commands below regenerate it. No person placement or
live simulator data selects a view or changes the route.

## Wider 2D scope

On all 1,422,292 known-free native cells, the existing conservative continuous
camera-fan test certifies 1,384,099 entire 0.03 m squares. It leaves **38,193
unproved cells**, including **35,137 previously nominal-visible cells**. These
are failures of this sufficient bound, not measured missed people. Projecting
every collision surface through z=0.02–1.8 m can block a ray that actually
passes above a low object or below a thin tabletop.

Applying the existing source-body collision proof to those 38,193 cells
proves all-yaw collision throughout 34,247 cells for the standing prism and
35,563 for the other box. Among the cells not excluded, respectively
**2,606 and 2,275 are inside the physical warehouse bounds**; **1,340 and 355
are outside** and remain explicit, rather than disappearing from the map
denominator. Nonexcluded cells are not thereby proved free placements.

A tighter outer support polygon for the same accepted camera-position disk
and heading interval, with exact rear-mount radial extrema, certifies 40 more
of the 38,193 cells. Joining both body classifications to the remaining set
leaves **2,576 internal cells for the prism and 2,250 for the box**. The latter
set is a subset of the former. The 3D experiments below use their 2,576-cell
union. This is a second-stage investigation, not a proof for exterior floor
or every originally body-excluded cell's visual appearance.

## Conditional 3D bounds

For each target square, one fixed planned view must work for every accepted
source xy/yaw pose. Camera origins are enclosed by supporting half-planes of
the complete rear-mount arc plus the position disk. Target squares optionally
expand by a horizontal disk, enclosed by an outer 32-gon. The convex hull of
all camera origins and target-height endpoints contains every connecting ray.
Its half-plane bounds are recomputed over every input vertex with an outward
1e-8 m margin. A fixed collision triangle touching that volume blocks credit.
Boxes are exact; cylinders use **outer** 144-gons for visibility. The nominal
camera must also be outside the closed fixed solids. Qhull supplies facet
directions; dropping duplicate directions only enlarges this conservative
enclosure. This uses floating arithmetic and explicit margins, not formal
machine-checked exact arithmetic.

Analytic inequalities additionally require the root's measured horizontal
range and optical-depth bounds, target depth above the 0.3 m sensor clip, and
full horizontal **and vertical** pixel framing at 320×240 with
fx=fy=221.76500408, cx=160, cy=120. The optional 2° residual rotation domain
enlarges mount-position and image-plane uncertainty. A conditional camera
domain must be justified independently; planar xy/yaw mission gates alone do
not bound height or tilt. The separate [virtual-TF audit](virtual-tf-domain.md)
explains a structural planar domain for the configured producer chain and
clearly separates it from the physical render camera.

| Target height / horizontal expansion | Camera domain | Certified / 2,576 | Still unproved |
| --- | --- | ---: | ---: |
| 1.05–1.30 m / root column | z 0.20–0.30 m, rotation ≤2° | 1,104 | 1,472 |
| 1.05–1.30 m / 0.46 m bounding cylinder | z 0.20–0.30 m, rotation ≤2° | 389 | 2,187 |
| 1.05–1.30 m / root column | virtual planar z≈0.24353 m | 1,309 | 1,267 |
| 1.05–1.30 m / 0.46 m bounding cylinder | virtual planar z≈0.24353 m | 474 | 2,102 |
| 1.30–1.55 m / root column | virtual planar z≈0.24353 m | 2,254 | **322** |
| 1.30–1.55 m / 0.46 m bounding cylinder | virtual planar z≈0.24353 m | 2,061 | **515** |

The upper band was declared separately before those runs; the lower-band
failures remain recorded. A whole bounding cylinder is deliberately stronger
than visibility of the actual body mesh. Its 0.46 m radius encloses the two
cached source visual meshes under the explicitly interpreted asset transforms;
it is not a universal human radius. The optional visual-bounds tools record
that interpretation, which still needs reconciliation with the renderer's
asset loading. Static **collision** triangles have not been proved to enclose
all static **visual** occluders.

None of these bands establishes the detector box's central ROI. An upper head
or torso patch can be clear while central-ROI body depth is inadequate. A
column miss likewise does not imply an invisible person. The geometry-only
[shelf-edge validation notes](../geometry-gap-validation.md) retain that
distinction. Actual RGB, valid central-ROI depth support, recognition,
source-time localization and scene registration remain independent checks.
Only the 2,576-cell internal union received this new 3D framing test. Cells
passing the earlier 2D fan were not all rerun through the stricter calibrated
3D pixel-framing test, and cannot inherit whole-body or central-ROI guarantees
from that 2D result. This is not a complete all-floor 3D proof.

The residue is presently **unexplained by this sufficient proof**. Thin
tabletops and overly broad swept volumes are plausible proof conservatism;
they are not established explanations for every cell. No continuous
impossibility or inherent unobservability result has been obtained. Additional
geometry-only vantages remain an option after distinguishing real misses from
proof conservatism and actual scene/camera errors. No route changes were made.

## Tests and reproduction

Dependencies are C++17, the installed nlohmann JSON headers, Ruby 3.2 and Qhull
development headers/libraries (observed `libqhull-dev` 2020.2-6build1). Optional
visual inspection uses Assimp 5.3.1. No ROS, Gazebo, navigation or project build
is started. Fixed source assets must be cached as required by the existing
[boundary extraction](../coverage-boundary-tools/README.md) and
[body extraction](body-occupancy.md) instructions. Run from the repository root:

```bash
audit_root=/tmp/cse180-global-repro
mkdir -p "$audit_root"
ruby docs/coverage-boundary-tools/extract-scene.rb --output "$audit_root/scene.json"
ruby docs/coverage-tools/extract-body-fixtures.rb "$audit_root/bodies.json"
ruby docs/coverage-tools/source-visual-bounds.rb \
  /root/.gz/fuel/fuel.gazebosim.org/openrobotics/models/malevisitoronphone/2/meshes/MaleVisitorStatic.obj \
  '/root/.gz/fuel/fuel.gazebosim.org/plateau/models/casual female/1/meshes/casual_female.dae' \
  "$audit_root/source-visual-bounds.json"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/global-floor-audit.cpp -o "$audit_root/audit"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/global-floor-refine.cpp -o "$audit_root/refine"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  docs/coverage-tools/body-occupancy.cpp -o "$audit_root/body"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/global-3d-cell-proof.cpp -lqhullcpp -lqhull_r -o "$audit_root/proof"
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/global-3d-cell-proof-tests.cpp -lqhullcpp -lqhull_r -o "$audit_root/tests"
"$audit_root/audit" "$audit_root/scene.json" \
  /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  docs/assets/coverage-fine-gaps.csv "$audit_root/all" 0

# Suppress only enormous per-yaw diagnostic logs, not classifications.
mkdir -p "$audit_root/body-cell"
ln -sf /dev/null "$audit_root/body-cell/MaleVisitorOnPhone-unexcluded-yaws.csv"
ln -sf /dev/null "$audit_root/body-cell/casual_female-unexcluded-yaws.csv"
"$audit_root/body" "$audit_root/scene.json" "$audit_root/bodies.json" \
  "$audit_root/all/unproved.csv" "$audit_root/body-cell" 0.021213203435596427
"$audit_root/refine" "$audit_root/scene.json" "$audit_root/all/unproved.csv" "$audit_root/refined"
ruby docs/coverage-tools/select-global-body-cells.rb "$audit_root/refined/unproved.csv" \
  "$audit_root/body-cell" "$audit_root/selection"
"$audit_root/tests" "$audit_root/scene.json" "$audit_root/selection/targets.csv" "$audit_root/tests-column"
"$audit_root/tests" "$audit_root/scene.json" "$audit_root/selection/targets.csv" "$audit_root/tests-cylinder" 0.46
for profile in wide-lower planar-lower planar-upper; do
  for radius in 0 0.46; do
    "$audit_root/proof" "$audit_root/scene.json" "$audit_root/selection/targets.csv" \
      "$audit_root/$profile-r$radius" "$radius" "$profile"
  done
done
ruby docs/coverage-tools/publish-global-audit.rb "$audit_root" \
  "$audit_root/scene.json" "$audit_root/bodies.json" "$audit_root/record.json"
```

The tests pass 198 geometric checks and 40 positive analytic frustum cases;
138,240 root-column and 1,105,920 cylinder pose/height samples corroborate
the bounds. These samples do not replace their continuous enclosure. An
earlier synthetic enclosing-box test failed because its fixture name was
empty; the fixture was corrected and the full tests rerun. That failed
attempt is not counted as a pass. The test does not measure physical image
depth, detector processing, localization or mission acceptance.

The asset-specific Ruby visual-bounds reader interprets the cached COLLADA's
node matrices with meter=1 and Z_UP, then applies its SDF visual pose. An
independent Assimp check uses `AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION`
and pretransformed vertices, agreeing within 1e-6 m. Reproduce optionally:

```bash
g++ -std=c++17 -O2 docs/coverage-tools/source-visual-bounds-assimp.cpp \
  -lassimp -o "$audit_root/visual-assimp"
"$audit_root/visual-assimp" \
  '/root/.gz/fuel/fuel.gazebosim.org/plateau/models/casual female/1/meshes/casual_female.dae' \
  "$audit_root/female-assimp.json"
```

Agreement between two parsers does not verify the Gazebo renderer's asset
loading or prove the fixed collision scene contains every visual occluder.
