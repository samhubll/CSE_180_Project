# Coverage critical path

The unchanged **74-stop/592-view** route needs no new waypoint merely to classify
its **3,496 nominal misses /3.1464m²**. Existing conditional source-geometry
accounting assigns445cells to continuous2D LOS and3,041/3,051 to all-yaw collision
for the male/female source bodies; ten male cells have a separate exterior
solid-wall/body-crossing proof. No nominal cell or the1,422,292-cell denominator
is removed. These are two-model statements, not arbitrary-body, detector or ROI
coverage. See [the complete accounting](coverage-gap-audit-20261203.md).

**E7 remains unproved in the broader execution and physical-camera scope.**
The global continuous2D test leaves38,192cells; existing refinement leaves38,152.
A direct join of the pinned source-body records gives:

|Declared body|Collision excluded|Nonexcluded internal|Nonexcluded exterior|
|---|---:|---:|---:|
|Male prism|34,237|2,575|1,340|
|Female box|35,547|2,250|355|

The internal union is2,575 and the exterior union is1,340. Nonexcluded cells are
not proved feasible body placements. The ten-cell exterior proof does not cover
the exterior union; a rectangle crop or robot-clearance filter cannot erase it.
Conditional3D tests on the internal union leave**321root-column cells in19groups**
or**664wider-camera/0.46m-patch cells in16groups**. These profiles overlap and are
not measured missed-person areas. Full group bounds remain in the linked
[data record](data/coverage-critical-path-20261203.json) and original component
files; the largest wide groups contain195east,128west and66north cells.

The smallest supported next steps are:

1. Retain the nominal physical explanations and finish source-body/floor/yaw
   eligibility of the broader residuals. Exclude only with actual whole-cell,
   all-yaw collision or applicable physical-domain proof. Failure of a
   conservative visibility bound does not itself prove a miss or impossibility.
2. Test **retained stop53/index52**, `(-4.735,19.655)`, first yaw0, current0.05m
   gate, using its unchanged scan. An existing geometry-only south-aperture
   study identified a nearby opportunity; its finite38/66center-ray result
   does not transfer to the exact retained pose. No new coordinate is proposed.
3. Inspect **retained stop56/index55**, `(13.265,13.055)`, current first yaw0 and
   gate0.25m. The existing **unadopted** π/8 phase policy certifies141/141largest
   planar cells and190/195broader root-column cells, but0/195wide-patch cells.
   Phase replacement needs a complete no-loss regression; duplicate-coordinate
   visits currently conflict with the distinct-XY test.
4. For physically feasible residuals, distinguish conservative bounding patches
   and swept volumes from genuine blocked/framing cases using the actual source
   bodies, visual occluders and a justified physical camera/execution domain.
   Virtual planar TF and short-run localization maxima do not bound every
   rendered camera pose. Choose a new reachable geometry-based viewpoint only
   after an admissible region remains unresolved by retained views. Any adopted
   change needs geometry regression and affected source/runtime/full-route checks.

The already-computed nine-policy pool certifies**221/664wide-patch cells**, leaving
**443 in nine groups**. It certifies zero of the largest195-cell eastern group,
not zero of all664. These hypothetical union gains are not current-route gains
or global no-loss evidence. Existing narrower-profile unions leave66/321planar
and71/514wider-camera root-column cells unproved.

All25 original input entries and the route header hash were verified unchanged;
component counts/bounds were regrouped from pinned CSVs. This review performs no
new visibility proof, inference, placement, runtime or source edit. The original
a956 proof lineage is retained beside current9df's unchanged geometry inputs.
Actual NN recognition and central-ROI depth remain separate measurements.

E7 requires complete geometry analysis, execution-tolerance treatment,
individually explained residuals and zero **unexplained** safe/open gaps. The
nominal taxonomy's zero cannot establish those broader zero metrics.
`full_coverage:false` and **E7 pending** remain. Raw helper packaging and final
workspace acceptance are separate unverified work.
