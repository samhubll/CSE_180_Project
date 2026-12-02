# Source-body occupancy is separate from floor visibility

This record is historical evidence for the former tight73 header
`d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a`
and its declared input subsets. Its JSON hashes and failed/unverified checks
remain unchanged. See the [current restored74 audit](restored-viewpoint.md) for the
replacement header, current nominal gaps and explicit continuous-certificate
losses. The old conditional 3D results are not relabeled as current evidence.

This offline validation reads no person placements or Gazebo/ROS APIs. It uses
only the fixed warehouse source geometry, every native map-only missed cell,
and two independently declared collision bodies extracted from cached model
SDFs. Production never reads the fixtures or these results. It does **not**
claim E7 PASS, recognition, or full floor coverage.

The standing source's collision OBJ is a closed convex eight-vertex prism,
with x bounds [-0.113582,0.340983], y [-0.299005,0.202216], and z
[0,1.745403] m. Its root is eccentric; a generic 0.115 m body-radius exclusion
would be incorrect. The other source's collision is a 0.76 × 0.33 × 1.77 m
box centered at z=0.9 m. These are exact source collision shapes, not universal
human dimensions or visual silhouettes. SDF/mesh identities are retained in
[the summary](../assets/coverage-body-source-summary.json).

For each root and each 1° yaw interval, the C++ tool clips fixed collision
surface triangles against all six inward-offset body half-planes. A surviving
point proves positive collision. The offset is `R_xy * pi/360 + epsilon` for
point-center mode. Rotating any body point by at most 0.5° moves it at most
`R_xy*pi/360`; therefore this is a complete interval certificate, not just 360
sampled poses. An interior body-axis point already inside a fixed solid also
provides a rotation-invariant collision witness. Two independent mesh-membership
rays must agree. Fixed boxes are exact; cylinder rejection uses an **inscribed**
144-gon, which cannot invent collision outside the actual cylinder.

Whole-cell mode additionally offsets by `sqrt(2)*0.015` m, enclosing the full
0.03 m native-cell square in a root-translation disk. Axis witnesses need this
same clearance inside the body. Center and cell results are kept separate.
Neither mode silently removes an original map gap or certifies an unexcluded
placement as physically free.

| Current 3,509 native misses | Standing prism | Other source box |
| --- | ---: | ---: |
| All-yaw collision proved at the center | 3,285 | 3,320 |
| Collision proved throughout entire cell and every yaw | 3,273 | 3,306 |
| Entire cells not excluded | 236 | 203 |
| Internal cells not excluded | 226 | 203 |
| Those internal **centers** without fixed-27 physical LOS | 0 | 0 |

Ten unexcluded standing-prism cells remain exterior to the warehouse bounds;
they remain in the original denominator. The
[combined cell table](../assets/coverage-body-cell-classification.csv) retains
all 3,509 cells, both body results, and center-only LOS witnesses.

The 72-stop audit left one internal center capable of accommodating the source
prism near an existing shelf, despite a 0.115 m root-column clearance. That
counterexample motivated the geometry-only addition `(5.525,0.245)`, now stop
5, rather than deleting the target. The 73-stop map model newly sees three
native centers and retains 3,509 generic map-only misses. The old 72-stop
artifacts remain named explicitly.

A witness for a target **center** is not a visibility certificate for every
point throughout its cell. Fixed-27 camera-pose checks likewise do not cover
every allowed pose continuously. The separate [joint cell proof](joint-cell-proof.md)
now combines subdivision with continuous source-pose/target bounds for this
residual subset. Current visual geometry, actual framing and recognition remain
unverified. The model-specific collision explanation cannot certify arbitrary
smaller bodies or partially intersecting fixtures. `full_coverage:false` and
E7 pending remain explicit.

## Reproduce

Run from the repository root, with cached course assets installed. These are
standalone C++/Ruby commands; no workspace build or simulator is started.

```bash
mkdir -p /tmp/cse180-body-repro
ruby docs/coverage-boundary-tools/extract-scene.rb --output /tmp/cse180-body-repro/scene.json
ruby docs/coverage-tools/extract-body-fixtures.rb /tmp/cse180-body-repro/bodies.json
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  docs/coverage-tools/body-occupancy.cpp -o /tmp/cse180-body-repro/body_occupancy
/tmp/cse180-body-repro/body_occupancy --self-test
/tmp/cse180-body-repro/body_occupancy /tmp/cse180-body-repro/scene.json \
  /tmp/cse180-body-repro/bodies.json docs/assets/coverage-fine-gaps.csv /tmp/cse180-body-repro/point
/tmp/cse180-body-repro/body_occupancy /tmp/cse180-body-repro/scene.json \
  /tmp/cse180-body-repro/bodies.json docs/assets/coverage-fine-gaps.csv /tmp/cse180-body-repro/cell \
  0.021213203435596427
```

Regenerate physical LOS first with the boundary-tools README, then publish:

```bash
ruby docs/coverage-tools/publish-body-audit.rb \
  /tmp/cse180-body-repro/point /tmp/cse180-body-repro/cell \
  /tmp/cse180-boundary-repro/physical-los-witnesses.csv \
  docs/assets/coverage-fine-gaps.csv /tmp/cse180-body-repro/assets
```

The actual standalone self-test passed 17 checks: triangle interior crossing
with all vertices outside, containment, boundary contact, erosion, rotation,
center-versus-cell rejection, degenerate faces and malformed sizes/poses/names.
Both source fixtures additionally passed their real-body clipping self-checks.
This does not replace the project's perception or full Gazebo acceptance.
