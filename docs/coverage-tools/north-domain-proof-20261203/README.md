# Broader north-domain proof: source-only replay

This offline C++ unit extends the existing ten-cell north-wall argument to the
complete broader exterior tables: 1,340 male records and 355 female records,
union 1,340 cells. It explains those exact modeled bodies' inability to enter
warehouse free interior through the north wall. Outdoor ground remains real;
the generic floor denominator and nominal gap allocation are unchanged.

The exact source collision bodies are the closed convex eight-vertex/six-face
MaleVisitorOnPhone prism and transformed casual_female box. This does not use
the convex hull of a nonconvex visual humanoid. Root height is zero, roll/pitch
zero, every root point in each closed 0.03m square and every yaw are included.
Both contain the yaw-invariant axis anchor `(0,0,1.7)` strictly inside.

For an interior point P, Px lies within source building bounds [-15,15] and
Py is behind the conservative inner north plane. The segment from root anchor
R toward P has crossing fraction
`t <= (maxRootY-slabLo)/(maxRootY-inner) < 1`.
Its crossing X is therefore between
`(1-tmax)*minRootX+tmax*(-15)` and
`(1-tmax)*maxRootX+tmax*15`; Z remains within the actual body height.
The code certifies the resulting connected, closed prism inside the **same
north-wall component**, using zero boundary-triangle AABB overlaps and two
agreeing component-specific interior rays. Convexity then makes entry imply
body/wall penetration. No radius mask or arbitrary rectangle deletion is used.

The actual source mesh has 3,192 triangles and 19 closed components; the unique
north component is 2 with 196 triangles. The two original proof calls exited 0,
with 1,717 checks and byte-identical results. The first standalone compilation
failed because a vector index accessor was read-only; its source/log/exit 1 are
retained in history/. The corrected original source is also preserved there.
The portable source changes **only that corrected source's include path**.

Run from the repository, after course resources and C++17/nlohmann headers are
installed as described in SETUP.md:

```bash
python3 docs/coverage-tools/north-domain-proof-20261203/reproduce.py \
  /tmp/NEW_NORTH_DOMAIN_REPLAY
```

The script verifies staged source/support/table/reference hashes and all ten
cached source-resource hashes before use. It builds one standalone C++ process
with `nice -n15 g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic`, then runs it at nice 15.
Output, logs, receipts and the ELF go only in the new output directory. No ROS,
Gazebo API, original workspace build, process control or production code runs.
It requires the result and all 1,695 body-specific selected records to match the
original hashes. To relocate the source cache, add
`--fuel-cache /absolute/path/to/fuel.gazebosim.org`.
The script remaps only the recorded cache prefix and still verifies bytes.

Exact versioned model/resource locations and hashes are in
[inputs/resource-pins.json](inputs/resource-pins.json). The warehouse STL, model
assets and ELF are deliberately external. The copied scene/body JSONs describe
source geometry, with no runtime person placements. Filtered cell tables retain
verbatim rows from the two original full tables; provenance pins those full
inputs. The supporting body/geometry code is copied byte-for-byte, with licenses
retained. COLCON_IGNORE applies only to this new offline unit.

The public [result note](../../coverage-north-domain-proof-20261203.md) and
[record](../../data/coverage-north-domain-proof-20261203.json) distinguish this
source-body domain explanation from unresolved internal/3D visibility, actual
camera/ROI support, recognition and mission execution. E7/full_coverage remain
false; this is not an arbitrary-body or all-world-floor proof.
