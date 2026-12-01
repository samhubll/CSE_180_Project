# Reproduce the fixed-source warehouse boundary audit

These standalone C++17/Ruby tools have no ROS/Gazebo API, motion, person-location,
robot-truth, or live entity inputs. They independently examine the frozen route;
production never reads these tools, fixtures, or results. `COLCON_IGNORE` keeps
this validation directory outside package discovery.

Run from the repository root in the course container. Required dependencies are
Ruby with standard `rexml`, a C++17 compiler, and the already available
`nlohmann/json.hpp`. The cached fixed Fuel models and course map remain external.
No model mesh, full world SDF, robot, person, dynamic chair placement, or weights
are copied into this directory.

## Pinned inputs

`fixed-includes.json` is a reduced snapshot of only the 21 fixed warehouse
asset inclusions from `/tmp/nav2_yft73smi.sdf`. It records that original file's
SHA256 but omits every person/robot inclusion and the non-static chairs. The
pallet include is an XML comment and therefore absent. It is source geometry,
not a target/scenario catalog. The original source-world hash is
`2bec8475bacf5c54fb5dbbe220ea534fe3659dda6e7b701578d07b043e53fe9b`.

The extractor reads each listed cached `model.sdf` afresh, including model/link/
collision poses and collision primitives. Only the Warehouse collision STL is
needed as a mesh. `source-sha256.txt` pins the model SDFs, collision STL, map,
native-gap CSV, reduced fixture, frozen route, and analysis sources. Verify it
before comparing a reproduction with the committed result:

```bash
sha256sum --check docs/coverage-boundary-tools/source-sha256.txt
```

The map has resolution 0.03 m, origin `(-15.1,-25)`, 1006 columns and 1674 rows.
PGM rows run downward, so a native center is
`x=-15.1+(column+0.5)*0.03`,
`y=-25+(1674-row-0.5)*0.03`. Free pixels exceed 229 under the course trinary
thresholds. Map and world coincide according to the assignment README. A new
map or source fixture needs fresh analysis, not comparison with these counts.

## Compile and run

Keep generated files outside the repository:

```bash
mkdir -p /tmp/cse180-boundary-repro
ruby docs/coverage-boundary-tools/extract-scene.rb \
  --output /tmp/cse180-boundary-repro/scene.json

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  docs/coverage-boundary-tools/boundary.cpp \
  -o /tmp/cse180-boundary-repro/boundary

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-boundary-tools/physical_los.cpp \
  -o /tmp/cse180-boundary-repro/physical_los

/tmp/cse180-boundary-repro/boundary \
  /tmp/cse180-boundary-repro/scene.json \
  docs/assets/coverage-fine-gaps.csv /tmp/cse180-boundary-repro

/tmp/cse180-boundary-repro/physical_los \
  /tmp/cse180-boundary-repro/scene.json \
  /tmp/cse180-boundary-repro/gap-continuous-columns.csv \
  /tmp/cse180-boundary-repro

ruby docs/coverage-boundary-tools/publish-results.rb \
  /tmp/cse180-boundary-repro /tmp/cse180-boundary-repro/assets

cmp docs/assets/boundary-audit-summary.json \
  /tmp/cse180-boundary-repro/assets/boundary-audit-summary.json
cmp docs/assets/boundary-audit-physical-los-summary.json \
  /tmp/cse180-boundary-repro/assets/boundary-audit-physical-los-summary.json
cmp docs/assets/boundary-audit-witnesses.csv \
  /tmp/cse180-boundary-repro/assets/boundary-audit-witnesses.csv
cmp docs/assets/boundary-audit-misses.csv \
  /tmp/cse180-boundary-repro/assets/boundary-audit-misses.csv
```

Optional fresh-world extraction is explicit:
`extract-scene.rb --world WORLD.sdf --output /tmp/scene.json`. It checks each
include's model URI against a fixed-asset allowlist **before reading its pose**;
all other inclusions are skipped. XML comments are ignored. It requires a unique
cached model version when the URI is unversioned. A fresh world is not an
identity match unless the pinned inputs also match.

## Methods and outputs

`boundary` checks every one of the 3,509 original missed native centers against
fixed collision solids. It composes world, model, link, and collision transforms.
Boxes and vertical cylinders are analytic. The Warehouse STL has 3,192 triangles,
4,788 undirected edges each occurring twice, and 19 closed components. Membership
uses the union of component interiors; two generic ray directions must agree.
The recorded run has zero ray disagreements.

Nine height samples are diagnostic. Continuous column results use a separate
query over **z=0.02–1.8 m**: clip every mesh/box surface triangle to that slab,
project each remaining closed polygon onto xy, and combine projected surface
intersection with solid membership at the slab's lower end. Upright cylinder
projections are exact circles; unsupported tilted cylinders raise an error.
For clear columns, horizontal distance is to this union of projected fixed
collision geometry. The slab is a declared query, not a universal human height.

`physical_los` considers only the 771 clear-column centers. A segment touching
any projected blocker is rejected, as is a camera column inside a blocker. It
checks endpoint containment, crossings, collinear overlap, and boundary contact
with a 1e-9 m intersection tolerance. Synthetic segment checks run at startup.
Avoiding the full slab projection conservatively clears corresponding height
rays contained within that slab. A blocked projection does not prove all actual
3D sight rays blocked. Visual meshes can differ from collision geometry; this
does not certify rendered image visibility. Vertical image framing is not evaluated.

A view also requires horizontal radial range **2.7–8 m**, optical-axis depth
**≥2.611 m** (and the 0.3 m sensor clip), **1.25 rad** horizontal FOV, and the
rear camera offset **0.0596 m** rotated by the actual tested heading. It reads
the unchanged 73-waypoint production header and eight scan offsets. A fixed
witness uses one waypoint and one intended heading at all 27 combinations:
center/eight boundary xy directions at that waypoint's stored 0.03/0.05/0.25 m
tolerance, crossed with yaw errors -10°, 0°, +10°.

Expected results: **2,738** centers intersect fixed geometry somewhere in the
slab; **771** columns clear, including **712** inside the outer warehouse xy
bounds and **59** outside. Physical LOS witnesses cover **578** nominally and
**572** with a fixed 27-probe witness. **199** fixed-27 residuals remain,
including 140 internal and all 59 exterior centers. Every one of the 177
internal audited centers with slab clearance ≥0.20 m has a fixed-27 witness;
that threshold describes results and excludes no target.

Generated detailed CSVs retain all memberships, columns, 27 outcomes for each
best nominal witness, separate nominal misses, and waypoint/camera collision
checks. The four published assets retain the summaries, all 771 per-point
witness records, and all 199 fixed-27 residuals with physical clearance. The
publisher independently verifies that all 3,509 inputs are known-free native
map centers. Variable wall time is omitted from published summaries.

These are static, finite geometric checks. They do not certify an entire cell,
continuous pose disk, robot footprint/navigation, person occupancy/full-body
visibility, dynamic occlusion, image framing, recognition, localization accuracy,
or executed coverage. No target denominator changes, no universal body-radius
assumption, and no full-floor PASS follow. See [the audit interpretation](../coverage-boundary-audit.md).

The explicit `*-baseline72` artifacts preserve the earlier 3,512-center result.
The model-specific, whole-cell occupancy follow-up is documented separately in
[body-occupancy.md](../coverage-tools/body-occupancy.md); it does not turn
center-only LOS or collision-model results into recognition/full-coverage PASS.
