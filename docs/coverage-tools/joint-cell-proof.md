# Conditional continuous geometry at the residual cells

This record is historical evidence for the former tight73 header
`d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a`
and its declared input subsets. Its JSON hashes and failed/unverified checks
remain unchanged. See the [current restored74 audit](restored-viewpoint.md) for the
replacement header, current nominal gaps and explicit continuous-certificate
losses. The old conditional 3D results are not relabeled as current evidence.

This extends the [source-body audit](body-occupancy.md) without changing the
original map-only denominator or claiming E7 PASS. Production does not read
these tools or body fixtures. Generic map coverage remains
`full_coverage:false`, with 3,509 native misses / 3.1581 m² sampled gap area.

The selected set is the 226 standing-prism and 203 other-source-box internal
cells not already excluded by whole-cell, all-yaw collision proofs. For each
cell or subcell, the tool tries one fixed view that covers every target point
and every accepted source pose continuously. It bounds camera origins by a
disk of radius `xy_gate + 2*0.0596*sin(10 degrees / 2)`, enclosed by a
circumscribed 128-gon. The convex hull of that polygon and all target-square
corners must avoid the complete fixed-collision projection through
z=0.02–1.8 m, including boundary touches. Analytic inequalities bound radial
range, optical depth and horizontal field of view across all heading and
translation errors. This is stronger than testing 27 poses.
It is a level-camera 2D model: roll, pitch and vertical image framing are not
bounded by this certificate.

If sight is not certified, the source-body collision certificate is attempted.
Otherwise the square is split into four, to depth at most 10. Every leaf stays
explicitly visible, collision-proved or unresolved. Sight is tried first, so
the areas below describe a proof partition, not measured occupiable floor.

| Profile / body | Initial selected cell area | Sight-certified allocation | Collision-proved allocation | Unresolved |
| --- | ---: | ---: | ---: | ---: |
| Former stop 5 xy gate 0.05 m / standing prism | 0.2034 m² | 0.2032057703 m² | 0.0001829773 m² | 0.0000112524 m² |
| Current stop 5 xy gate 0.03 m / standing prism | 0.2034 m² | 0.2033437500 m² | 0.0000562500 m² | 0 |
| Either profile / other source box | 0.1827 m² | 0.1827 m² | 0 | 0 |

Only stop 5's xy gate changed; coordinates/headings, measured range assumptions
and the other gates stayed fixed. The current
[summary](../assets/coverage-joint-cell-summary.json) retains both profiles,
source identities and limitations; [leaf records](../assets/coverage-joint-cell-leaves.csv)
retain the complete current partition. The 0.05 m baseline remains reproducible
from its frozen header. Ten synthetic polygon checks and 2,841,669 numerical
camera/target-frustum samples corroborated the analytic implementation. Sampling
is not a replacement for the continuous bounds.

This explains the declared internal **residual-cell subset** under two source
collision bodies. It is not a continuous proof for every previously visible
map cell, arbitrary human shapes, visual meshes, actual camera framing,
central-ROI depth support, recognition, localization or execution. Ten exterior
standing-prism candidate cells remain explicit. Actual scene/image evidence and
full mission acceptance remain required. A narrow root-column miss also does
not imply a whole person is hidden; the validation notes keep that distinction.

The later [global audit](global-cell-audit.md) separately checks previously
nominal-visible cells and retains substantial conditional geometric residues.
The zero in this document's selected subset must not be generalized to those
cells, all physical floor, central-ROI depth or recognition.

## Reproduce without ROS or Gazebo

First follow the body/boundary READMEs to create `/tmp/cse180-body-repro/scene.json`,
`bodies.json` and the body classification. Keep binaries and result directories
separate. From the repository root:

```bash
mkdir -p /tmp/cse180-joint-repro
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/joint-cell-proof.cpp -o /tmp/cse180-joint-repro/current
/tmp/cse180-joint-repro/current /tmp/cse180-body-repro/scene.json \
  /tmp/cse180-body-repro/bodies.json docs/assets/coverage-body-cell-classification.csv \
  /tmp/cse180-joint-repro/current-run 10

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  -Idocs/coverage-tools/baseline73-xy05 -Isearch/include \
  docs/coverage-tools/joint-cell-proof.cpp -o /tmp/cse180-joint-repro/baseline05
/tmp/cse180-joint-repro/baseline05 /tmp/cse180-body-repro/scene.json \
  /tmp/cse180-body-repro/bodies.json docs/assets/coverage-body-cell-classification.csv \
  /tmp/cse180-joint-repro/baseline05-run 10

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/joint-cell-proof-tests.cpp -o /tmp/cse180-joint-repro/math
/tmp/cse180-joint-repro/math /tmp/cse180-body-repro/scene.json \
  docs/assets/coverage-body-cell-classification.csv /tmp/cse180-joint-repro/math-run
ruby docs/coverage-tools/publish-joint-proof.rb \
  /tmp/cse180-joint-repro/current-run /tmp/cse180-joint-repro/baseline05-run \
  /tmp/cse180-joint-repro/math-run /tmp/cse180-joint-repro/assets
```
