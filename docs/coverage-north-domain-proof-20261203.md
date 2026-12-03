# Broader north exterior: conditional physical-domain proof

The standalone C++ proof accounts for **1,695 body-specific records** covering
**1,340 distinct exterior cells**: 1,340 for the exact male source collision
prism and 355 for the exact female source collision box. All 355 female cells
are in the male set. Each result includes the whole closed 0.03m root square
and every yaw at ground root height zero, with zero body roll/pitch.

| Source collision body | Cells | Minimum whole-square north separation | Interior axis-anchor margin |
|---|---:|---:|---:|
| MaleVisitorOnPhone convex prism | 1,340 | 0.100m | 0.041129282m |
| casual_female box | 355 | 0.130m | 0.085m |

All roots lie beyond the actual warehouse mesh's north boundary at Y=25m.
This extends the earlier ten-cell proof using the same pinned source geometry.
It does not claim the outdoor ground plane is absent or delete any map cell.
The generic **1,422,292-cell denominator**, nominal **3.1464m² gap allocation**
and frozen **74-stop/592-view route** remain unchanged.

The exact collision bodies are convex; the visual humanoid meshes are not
substituted by a hull. Both contain the yaw-invariant axis anchor `(0,0,1.7)`.
If such a body could extend into warehouse free interior, convexity would force
the segment from its interior body anchor to that point through the north
wall. A continuous bound encloses every such crossing for every root-square
position and yaw. The actual north-wall component alone contains that entire
bound: **zero boundary-triangle AABB overlaps**, plus **two agreeing interior
rays in that same component**. This handles the warehouse corners without
assuming the entire body envelope stays within the building rectangle.

The mesh has 3,192 triangles in 19 closed components; north component 2 has
196 triangles. Both actual proof calls exited 0, passed **1,717 checks** and
produced byte-identical results. Input scene, full body tables, source SDF/OBJ/STL
and helper hashes were checked before and after execution. A first compilation
failed on a read-only vector accessor; that source/log/exit 1 is preserved. The
corrected compile exited 0. A portable source-only replay is recorded separately.

[Source, exact exterior rows, helpers and replay recipe](coverage-tools/north-domain-proof-20261203/README.md)
are durable repository files. No external symlinks, compiled ELF or large model
asset is embedded. [The data record](data/coverage-north-domain-proof-20261203.json)
contains the actual result, source/resource hashes and execution receipts.

This is a physical-domain explanation for **these two exact source collision
classes**. It does not prove arbitrary body sizes, free-standing feasibility of
internal cells, visible body area, rendered occluders, central-ROI depth support,
recognition, localization accuracy or mission completion. The broader internal
2,575-cell and 3D 321/664-cell questions remain unresolved. **E7 and
`full_coverage` remain false.** No production route, profile, denominator or
previous hash-bound evidence was changed.
