# Gap accounting for the unchanged 74-stop route

The bounded offline audit accounts for the **3,496 nominal map misses** without
removing any cell from the **1,422,292 known-free-cell denominator**. It does not
resolve complete coverage, recognition, central-ROI depth or mission acceptance.
`full_coverage:false` and `unexplained_reachable_open_area_zero_proved:false`
remain explicit in [the audit record](data/coverage-gap-audit-20261203.json).
No production route, map, threshold or acceptance criterion changed.

The route header remains
`eef3f912a685eebd3a47612b3f5fe7a6c7d1c1579729643fd449b1acd422409b`
(74 stops/592 views). The review joins existing frozen tables, checks their
hashes and computes connected components. It performs no new visibility proof,
detector inference, simulator query, motion or person-position selection.

## Nominal misses and their existing physical explanations

The native 0.03 m raster misses allocate **3.1464 m²** and form **542
eight-connected components**, using the existing map checker's adjacency.
**Zero missed centers are in the robot's reachable-safe 0.45 m-clearance
component; zero are clearance-safe disconnected centers.** The largest exact
map clearance among all missed centers is **0.106066017178 m**. Robot clearance
does not itself prove a person placement impossible.

| Largest component | Center bounds X / Y, m | Cells | Existing accounting for each source body |
|---|---|---:|---|
| 1 | [-3.985,-3.625] / [20.885,22.925] | 293 | 270 collision; 23 continuous 2D LOS |
| 2 | [-1.615,1.535] / [-1.975,-1.885] | 231 | All 231 collision |
| 3 | [-10.015,-9.655] / [21.185,23.045] | 221 | 182 collision; 39 continuous 2D LOS |

The complete per-cell and 542-component CSVs are pinned in the JSON record.
Their model-specific accounting is:

| Existing conditional class | MaleVisitorOnPhone | casual_female |
|---|---:|---:|
| Whole-cell continuous 2D fixed-source LOS | 445 | 445 |
| Whole-cell, all-yaw source-body collision | 3,041 | 3,051 |
| Whole-cell outside warehouse interior, with solid-wall crossing proof | 10 | 0 |
| Unassigned within this nominal-subset taxonomy | 0 | 0 |
| Total, retained in the generic nominal metric | **3,496** | **3,496** |

The 445 LOS certificates use the separate fixed-source collision geometry;
they are not new raster coverage gains. The collision certificates cover every
root translation within its whole 0.03 m square and every yaw for the exact
declared source shapes at ground height: the eccentric male collision prism
and the female 0.76 × 0.33 × 1.77 m collision box. Their source identities and
method are recorded in [the body audit](coverage-tools/body-occupancy.md).
Those shapes are not universal human dimensions or visual silhouettes.

The ten male exterior cells have whole root squares at Y=[25.10,25.13] m,
beyond the actual warehouse building mesh. The existing continuous solid-wall
and convex-body proof prevents an eligible body rooted there from extending
into the warehouse. It does not declare the separate outdoor ground absent.
The [domain review](coverage-domain-review.md) retains that proof and its
limitations. This audit does not extend it to all exterior cells.

Thus the **nominal-subset taxonomy has no unassigned cell under these two
models**. That narrow result does not establish zero unexplained open-floor
visibility, arbitrary-body coverage, recognition or valid central-ROI depth.
The generic gaps and denominator remain unchanged.

## What remains unproved

The separate global continuous 2D result leaves **38,192 unproved cells**,
including nominal-visible cells. These are insufficient-proof domains, not
38,192 demonstrated missed people. Existing refinement adds 40 certificates,
leaving 38,152. Joining the existing source-body collision exclusions leaves
**2,575 male / 2,250 female nonexcluded internal root cells; their union is
2,575**. “Internal” here means whole root squares within the declared building
rectangle. “Nonexcluded” does not prove an actual collision-free body yaw or
complete physical-floor containment.

Existing conditional 3D tests on that same 2,575-cell set leave **321 planar
upper-root-column cells** or **664 wide-camera/enclosing-0.46 m-patch cells**
unproved. The target band is Z=[1.3,1.55] m, with the respective declared
camera-height/tilt and robot-pose bounds. An exact total of physically feasible,
actually unobserved open floor cannot be inferred from these tables. Body
appearance, visual occlusion and central-ROI depth remain separate requirements.

The largest planar upper-root component has **141 cells** at X=[14.045,14.765],
Y=[9.425,10.205] m. A preexisting geometry-only phase policy at **current stop
56/index 55, XY=(13.265,13.055), first yaw π/8, ordinary 0.25 m gate**, has
existing conditional certificates for all 141. Its exact nominal map clearance
is 1.695 m, accepted-disk lower bound 1.445 m, and it is in the cleared component.
The historical policy ID is `phase22_stop55`; that ID is not the current stop
number. This is a concrete prospective validation option derived from residual
geometry; no new phase or waypoint is adopted.

The largest broader 0.46 m-patch component has **195 cells** at
X=[14.045,14.855], Y=[9.275,10.205] m. The same phase certifies 190 of those
cells only in the narrower root-column domain. It certifies **zero** in the
0.46 m-patch domain, and the entire old nine-policy pool certifies zero there.
Those 195 cells remain unproved; neither physical infeasibility nor actual
detection failure is claimed. The next-largest broad-patch component has 128
cells at X=[-11.755,-11.545], Y=[5.435,6.035] m.

Replacing an existing heading phase requires a regression review. Appending
a duplicate-coordinate phase visit conflicts with the present distinct-XY
test and requires an explicit design decision; this audit changes no test.
Actual independently selected camera/depth checks and source-bound mission
acceptance remain necessary. No complete-coverage or E7 PASS follows here.

## Reproduction and evidence

The actual command completed with exit 0:

```bash
nice -n15 python3 /tmp/cse180-nominal-gap-accounting-20261203/account.py \
  > /tmp/cse180-nominal-gap-accounting-20261203/account.log
```

For a repeat, copy the pinned `account.py` into a new output directory and run
it there. The script reads only the named frozen CSV/JSON/source records and
writes its own directory. It verifies exact old policy target-index/witness
agreement; it does not compile or rerun the expensive geometry proofs. The
JSON records the command, helper, raw outputs and input SHA256 values. Those
private raw/helper files must accompany the later workspace package; this
document does not claim their final packaging has already passed.
