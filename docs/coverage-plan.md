# Warehouse coverage plan

The current plan has **74 hardcoded C++ stops / 592 required views**, **2.7–8 m radial camera
range**, a separate **2.611 m minimum optical-axis usable depth**, **1.25 rad
horizontal FOV** and **at least 0.45 m conservative mapped goal clearance**.
The new near bounds come from the [near-range validation](near-range-validation.md),
not from a coverage-percentage adjustment. The sensor's 0.3 m depth clip
remains a separate constraint.

At exact planned poses the route sees all **1,156,916 reachable safe-floor
cell centers** in the native 0.03 m map. **3,496 known-free edge-floor cell
centers remain unseen**, corresponding to **3.1464 m² sampled gap area** and
99.7542% all-known-free visibility. Full coverage remains **partial/unproven**;
edge floor stays in the denominator. These are geometry results, not person
recognition, localization accuracy or completed-mission results.

The plan is in [coverage_plan.hpp](../search/include/search/coverage_plan.hpp),
the [waypoint CSV](assets/coverage-waypoints.csv) and the
[native metrics JSON](assets/coverage-metrics.json). The scan policy remains
**eight headings 45° apart**, with image-time pose/evidence gates. Mission
execution and home return need separate runtime evidence.

![Ordered warehouse viewpoints and remaining gaps](assets/coverage-plan.png)

The [current source/asset record](assets/coverage-route-assets-reproduction.json) pins the new header and generated tables. The [SVG](assets/coverage-plan.svg) preserves numbered stops, first headings,
map coordinates, scale, north, occupied/unknown cells and 0.15 m visibility
samples. Label leaders identify crowded goals. Dashed links show order, not
collision-free paths. Native residuals are listed individually in the
[fine gap CSV](assets/coverage-fine-gaps.csv).

## Map and candidate geometry

The fixed course map is
`/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm`, with its adjacent YAML:
1006 × 1674 cells, 0.03 m resolution and origin `(-15.1,-25,0)`. Its extents
are x = -15.10 to 15.08 m and y = -25.00 to 25.22 m. The nominal launch start
`(2.12,-21.3)` selects the connected floor component and ordering seed; the
mission must record its actual starting pose for return. Person truth,
reported people and validation placements were not inputs to this plan.

Trinary free/occupied/unknown areas are respectively **1280.0628 m²**,
**27.8559 m²** and **207.7209 m²**. Unknown cells are opaque and untraversable.
An exact Euclidean distance transform subtracts the blocked-cell half diagonal
and a stored point's displacement from its cell center, giving a conservative
clearance for its exact x/y. Four-connected flood fill at 0.45 m clearance
contains **1041.2244 m²**; 0.0063 m² of otherwise clear floor is disconnected.
The connected component spans x = -14.545 to 14.585 m and
y = -24.535 to 24.755 m. Nav2's configured robot and inflation radii are
0.22 m and 0.70 m; the 0.45 m planning criterion is an additional goal filter.

The target denominator also retains approximately **238.8384 m²** of
known-free edge/disconnected floor outside that robot-center component.
Occupied and unknown cells remain excluded from that denominator. Raster
flecks and narrow rack gaps stay in the figures; their physical relevance is
examined below rather than used to improve the percentage by omission.

## Refinement and order

The historical 52-stop plan, using a 3.2–8 m annulus and no measured axial
near bound, left 384 coarse-grid targets unseen, including 53 safe targets.
Map-only candidate selection and finite set cover produced an intermediate
76-stop route. Checking every native cell then found 19 additional safe
targets; a first-view replacement and one added view produced the 77-stop
3.2 m baseline. That baseline saw 1,418,304 native free targets and all safe
targets, but retained four misses with exact mapped clearance ≥0.20 m.

The final refinement follows new, independently validated near-range data:

1. Keep **2.7 m radial minimum, 8 m maximum and 2.611 m optical-depth minimum**
   in every visibility calculation, including candidate evaluation. On-axis
   near trials do not establish equal radial reach at FOV edges.
2. Retain the 77 prior views and 17 older geometric positions not in that
   route. Add a specifically checked near-pocket view and 25 further
   map-only candidates proposed on a 0.30 m lattice using sparsely covered
   target samples. Evaluate the entire **120-view pool at native 0.03 m**.
3. Solve a finite cover problem that preserves **every native target visible
   from the old 77-stop/minimum-3.2 m plan**, retains the updated visibility
   of those 77 views, covers the four ≥0.20 m misses, and requires the robust
   near-pocket viewpoint. A 70-view cover is optimal within this frozen pool;
   this is not a continuous-viewpoint or globally optimal-route claim.
4. Order the selected views with shortest four-connected clearance-grid
   distances and repeated segment reversal, keeping their stored viewing
   phases. Multiple deterministic initial orders reduce avoidable detours.

The 70-stop result above is retained as the nominal-coverage baseline. Its
allowed-pose probes exposed real open-floor gaps: the worst common-error case
missed 14 safe samples, and the union across those cases contained 22 distinct
safe targets. A stronger audit, requiring one fixed waypoint and heading per
target to work at every own-pose probe, found eight additional west-aisle
counterexamples after the first correction. These failures are retained in the
[70-stop counterexample CSV](assets/coverage-safe-counterexamples-baseline70.csv)
and [71-stop stronger counterexamples](assets/coverage-strong-safe-counterexamples-baseline71.csv).

The retained 72-stop refinement preserved the first two stops unchanged:

- Add **`(1.95,-20.7)`, first yaw 0, xy gate 0.25 m**, as stop 72 (now 73). One fixed
  intended heading per target covers all 22 southern counterexamples across
  all 27 own-pose/yaw probes: **594/594 cases**.
- Add **`(-11.75,-15.5)`, first yaw 0, xy gate 0.25 m**, as stop 22 (now 23), between
  the former stops 21 and 22. Fixed heading π/2 covers all eight stronger
  west-aisle counterexamples: **216/216 cases**.
- Move the former near-pocket view to **`(-9.121,19.739)`, first yaw 3π/16**,
  then stop 49 (now 50), and reduce only its xy gate to **0.03 m**. This repairs its
  accepted-disk clearance margin while retaining the four target views.

The former **73-stop** route added `(5.525,0.245)` with a 0.03 m xy gate as
stop 5. Its map, header and evidence remain preserved with
`-baseline73-shelfedge-xy03` names and header SHA256
`d6dfad030bcf7b8a71152ce30fc0ebb7c895c85be9200205d3d1d028a8cc420a`.
The older 0.05 m version remains separately named `-baseline73-xy05`.

The broad73 predecessor replaced that tight view with
`(3.575,-4.0)`, first yaw π, ordinary gate 0.25 m, as stop 4. It preserved
all tight73 nominal visible centers and gained 13, but lost 44 continuous
certificates elsewhere. Its exact header and artifacts remain
`-baseline73-broad`, header SHA256
`ec604d31a2a2b1fe589a0e2278a8a895b48ea9981034e40b6fd591776a18c56b`.
The [historical broad73 audit](coverage-tools/broad-viewpoint.md) retains that
tradeoff rather than describing it as robust no-loss.

The current **74-stop** route retains all 73 broad-route positions, headings
and gates, then adds **`(5.525,0.245)`, first yaw π/4, ordinary xy gate 0.25 m**
as **stop 6**, between current stops 5 and 7. Former broad73 stops 6–73 shift
by one; the near-pocket 0.03 m gate is now **stop 51**. The added view restores
all 44 lost continuous 2D certificates. Its exact nominal mapped clearance is
**1.695 m**; its entire 0.25 m disk retains **at least 1.445 m** clearance.
The broad stop 4 keeps its 1.395 m nominal /1.145 m accepted-disk bound.
All choices come from fixed warehouse/map geometry, independently of actual
person positions, expected counts or detections.

The [current restoration audit](coverage-tools/restored-viewpoint.md) records
recomputed results and limits. Both ordinary viewpoints remain geometric
candidates for actual camera validation: source-body frustum/LOS checks do not
establish actual detector boxes, valid central-ROI depth support or recognition.

All **74/74** exact goals are in the cleared connected component. The minimum
conservative nominal goal clearance remains **0.458786797 m**. Offline
four-connected travel is **388.320 m before return**, plus **0.780 m** to the
nominal ordering seed, totaling **389.100 m**. The previous broad73 route totaled 387.900 m; tight73 totaled 388.980 m; the retained 72-stop route totaled
387.780 m; the 70-stop baseline totaled
386.640 m and the earlier 77-stop ordering 392.400 m. These map-grid lengths
are not Nav2 paths or observed travel. The current route loses **zero** native
targets visible from broad73; nominal visibility is unchanged. It remains 13 centers above tight73. The restored ordinary viewpoint
addresses a geometry counterexample; it does not establish recognition or
complete floor coverage. The 72-stop baseline's visible native set was exactly
the same as the 70-stop baseline.

The [comparison CSV](assets/coverage-comparison.csv) retains the earlier
45/49/52/76/77/70/72-stop models and the current 74-stop result. The historical
0.3 m optical floor was sensor clipping only; the current usable optical
floor is 2.611 m. Baseline map/waypoint/gap artifacts remain explicit:
[52-stop map](assets/coverage-plan-baseline52.png),
[77-stop/minimum-3.2 map](assets/coverage-plan-baseline77-min3_2.png), and
[70-stop/minimum-2.7 map](assets/coverage-plan-baseline70-min2_7.png).
The [72-stop map](assets/coverage-plan-baseline72.png),
[metrics](assets/coverage-metrics-baseline72.json) and
[native gaps](assets/coverage-fine-gaps-baseline72.csv) preserve the immediate
predecessor rather than overwriting its failed boundary assumptions.
The [refinement-pool CSV](assets/coverage-refinement-pool.csv) keeps the original
120 candidates, the four focused changes, and historical 70/72/73 stop
numbers. No globally optimal robust-route claim is made.

## Nominal visibility and remaining floor

Each target is checked against all eight **exact planned headings**. The
camera is base position plus the measured `(-0.0596,0)` offset rotated by
heading. Credit requires camera radial range **2.7–8 m**, optical-axis depth
**≥2.611 m**, sensor depth **≥0.3 m**, the **1.25 rad sector**, and an
unobstructed supercover ray through the native 0.03 m map. Unknown/occupied
cells and boundary/corner touches block sight. A clear base-to-target line
alone earns no camera credit.

| Target grid and set | Visible / sampled | Visibility | Sampled gap |
| --- | ---: | ---: | ---: |
| Native 0.03 m, all known-free | 1,418,796 / 1,422,292 | 99.7542% | **3.1464 m²** |
| Native 0.03 m, reachable safe | 1,156,916 / 1,156,916 | 100.0000% | 0.0000 m² |
| Native 0.03 m, edge/disconnected | 261,880 / 265,376 | 98.6826% | **3.1464 m²** |
| 0.15 m, all known-free | 56,818 / 56,912 | 99.8348% | **2.1150 m²** |
| 0.15 m, reachable safe | 46,231 / 46,231 | 100.0000% | 0.0000 m² |
| 0.15 m, edge/disconnected | 10,587 / 10,681 | 99.1199% | **2.1150 m²** |

Use the native-grid result for final geometric status. The coarser grid skips
thin strips and isolated cells. Even native cell centers sample continuous
floor: 2D point visibility does not prove full-body visibility, framing,
recognition, localization accuracy or robust execution coverage.

The final route loses **zero** native targets visible from the former
77-stop/minimum-3.2 plan and gains **492** additional native targets. The old
52-stop coarse result remains 56,528/56,912 all-free and 46,178/46,231 safe,
with 8.6400 m² and 1.1925 m² gaps; it must not be confused with the current
route or its updated measured profile.

Largest remaining native clusters include:

| Map x interval (m) | Map y interval (m) | Cells | Sampled gap |
| --- | --- | ---: | ---: |
| -3.985 to -3.625 | 20.885 to 22.925 | 293 | 0.2637 m² |
| -1.615 to 1.535 | -1.975 to -1.885 | 231 | 0.2079 m² |
| -10.015 to -9.655 | 21.185 to 23.045 | 221 | 0.1989 m² |
| 11.885 to 13.925 | 4.475 to 4.565 | 153 | 0.1377 m² |
| -4.135 to -3.625 | 19.295 to 20.675 | 150 | 0.1350 m² |
| -6.985 to -6.805 | 21.575 to 22.415 | 141 | 0.1269 m² |

Of 3,496 native misses, **587** become visible only if the usable radial and
optical near limits are ignored; sensor clipping remains enforced. That is a
diagnostic, not coverage credit. The [coarse](assets/coverage-gaps.csv) and
[native](assets/coverage-fine-gaps.csv) gap CSVs retain every target. The
[clearance histogram](assets/coverage-gap-clearance-histogram.csv) includes
both the conservative goal-style clearance and exact distance to blocked
cell rectangles. The largest current missed target's exact clearance is
**0.106066 m**; **no native miss has exact clearance ≥0.20 m**. Narrow map
flecks are therefore a plausible explanation for many residuals, but no
body-size threshold removes them from the coverage denominator or earns a
full-floor pass.

### Previously missed body-clearance centers

Four native targets in the 77-stop/minimum-3.2 baseline had exact clearances
0.200125, 0.208926, 0.221472 and 0.237171 m. Two had no witness on a finite
1,156,916-position/eight-phase grid under that old near range; the largest
visible camera-distance upper bounds were 2.832126 and 2.807836 m. That was a
finite numerical result, not continuous impossibility.

All four are now visible from stop 51,
**`(-9.121,19.739)`, first heading `3π/16`, xy gate 0.03 m**. For each target,
the **same intended heading** works at the center plus eight boundary
directions, each with yaw errors -10°, 0°, +10°: **108/108 cases pass**.
A denser check also passes **59,204/59,204 cases** (center plus 360 boundary
directions, 41 yaw samples, four targets). The
[probe CSV](assets/coverage-near-pocket-probes.csv) and
[bounds JSON](assets/coverage-near-pocket-bounds.json) preserve the evidence.

The numerical 2D bounds extend beyond those samples: over the entire 0.03 m
position disk and ±10° yaw interval, radial range is **at least 2.708357 m**,
optical depth **at least 2.658243 m**, and the conservative maximum viewing
angle **13.137°**, inside the 35.810° half-FOV. A conservative outer envelope
of all camera origins, joined to each target, intersects no occupied/unknown
cell rectangle. These bounds certify the four declared map points under the
stated model, not physical execution or whole-body recognition.

Nominal exact goal clearance is **0.489 m** and its conservative lower bound
**0.480302 m**. Distance to blocked cell rectangles is 1-Lipschitz, so the
entire accepted 0.03 m disk retains exact clearance **at least 0.459 m**
(or at least 0.450302 m using the conservative nominal bound alone). A local
per-cell conservative estimator may return a lower value; that does not
invalidate the exact-distance bound. The earlier 70-stop point
`(-9.145,19.745)` with a 0.05 m gate reached only 0.415 m clearance and is
retained as a failed margin case. Tested 0.05 m alternatives at
`(-9.100,19.745)` and `(-9.095,19.745)` failed 21 and 24 of 108 visibility
cases respectively, and their disks also reached 0.445 m clearance. The
0.03 m gate is required by this chosen refinement; its actual navigation
precision remains unverified.

The [baseline candidate audit](assets/coverage-candidate-audit-baseline77-min3_2.csv)
and [baseline body audit](assets/coverage-body-clearance-audit-baseline77-min3_2.csv)
retain the earlier numerical failures. Current finite candidate diagnostics
are separate from those 3.2 m results; no failed 2.058 m recognition receives
credit.

The [current candidate audit](assets/coverage-candidate-audit.csv) tests all
1,156,916 cleared connected cell centers at eight first-heading phases against
the 94 coarse residuals, enforcing both new near limits. Eight targets have
nominal witnesses; 86 have none on this finite grid, including 15 visible only
when usable near limits are ignored. Six of the eight fail the 27 common-yaw
tolerance probes. Two low-clearance targets, `(-9.925,23.045)` and
`(-9.925,22.895)`, have configurations passing those finite probes but remain
**recoverable and uncredited** by the frozen route. A candidate-probe pass is
not actual execution or a proof for independent heading errors. These
unresolved edge samples, and numerical no-witness results that are not
continuous impossibility proofs, keep full-floor coverage partial.
The candidate audit was generated for the 72-stop route. Its 94 coarse input
gaps are byte-for-byte identical under the current 74-stop route, and candidate evaluation
depends on those targets, the unchanged map and unchanged camera policy.
It is retained applicable geometry evidence, not a newly executed experiment.

## Scan gates and execution sensitivity

Each stop has eight headings **45° apart**. FOV overlap is 26.62°, allowing
approximately 13.31° independent angular error before a sector gap; the
actual-yaw gate remains **10°**. The camera offset can change apparent bearing
by about 1.26° at 2.7 m and is modeled explicitly. Angular overlap alone does
not guarantee usable optical depth near the new radial minimum: viewing
phase and the separate 2.611 m optical gate both matter.

After stopping, require **0.5 simulated seconds settling**, then **at least
2.0 simulated seconds dwell** and **two distinct processed source images
captured after settling** at valid image-time poses/headings. Empty detection
arrays count as processed views. Transit images and delayed frames from an
earlier heading cannot earn scan credit. The perception callbacks must keep
running during navigation and scanning.

There are **36 goals with 0.05 m xy gates**, **one with a 0.03 m gate**
(stop 51), and **37 ordinary goals with 0.25 m gates**. Purple rings mark gates
at most 0.05 m. Action success or a computed path endpoint does not establish
arrival: actual map pose, stationary state and source-image timing must pass.

The [goal-disk CSV](assets/coverage-goal-disks.csv) separates nominal clearance
from an entire accepted position disk. Two retained goals, stops 50
`(-9.925,24.695)` and 53 `(-4.735,19.655)`, each have exact nominal clearance
0.465 m but a 0.05 m disk reaching 0.415 m. They meet the **nominal** 0.45 m
planning filter; the whole route does not have a 0.45 m clearance certificate
for every accepted pose. Nav2/costmaps and actual observed pose/clearance
remain necessary. The near-pocket correction must not be generalized to those
unchanged goals.

The [current 27-case sensitivity CSV](assets/coverage-pose-sensitivity.csv)
uses common world-direction position offsets and common yaw shifts. All
**46,231/46,231 coarse safe targets remain visible in every current case**;
known-free visibility ranges **56,751–56,818 / 56,912**. Two goals can fall
below the conservative planning-clearance threshold in these perturbations.
The [70-stop baseline CSV](assets/coverage-pose-sensitivity-baseline70-min2_7.csv)
retains the former 14-sample safe gap, rather than erasing the failure.

A stronger [fixed-witness audit](assets/coverage-strong-safe-summary.json)
requires **one fixed waypoint and one intended heading per target** to remain
visible at all nine own-position probes and all three own-yaw errors. The
74-stop route covers **46,231/46,231 safe targets at 0.15 m spacing**, leaving
zero finite counterexamples. Its [per-target witnesses](assets/coverage-strong-safe-witnesses.csv)
and [gap CSV](assets/coverage-strong-safe-gaps.csv) retain that result. This
avoids hiding independent heading/waypoint errors inside one common shift.
It is still a finite target/pose audit, not a continuous whole-floor proof.

The focused southern and western additions have separate continuous
position-disk/yaw bounds for their counterexample points. The
[southern bounds](assets/coverage-safe-counterexample-bounds.csv) certify all
22 targets, with conservative radial bounds 3.060–7.311 m, optical depth at least 2.684 m and no
opaque cell intersecting the conservative camera-origin fan. The
[western bounds](assets/coverage-west-view-bounds.json) certify all eight
west targets with radial range 4.135–4.816 m, optical depth at least 3.754 m,
viewing angle at most 28.473° and whole-disk exact clearance at least 1.530 m.
Neither certificate supplies whole-body visibility or a detector guarantee.

### Scope of the continuous geometry evidence

The current [global continuous 2D comparison](data/coverage-global-audit-restored74.json)
checks every known-free 0.03 m square and accepted source xy/yaw pose under
its conservative fixed-collision projection. It certifies
**1,384,100 /1,422,292 cells**, leaving **38,192 unproved**, including
**35,141 current nominal-visible centers**. Relative to broad73 it loses
**zero** certificates and gains **44**. These restore exactly the
[historical 44 losses](assets/coverage-continuous2d-certificate-losses-baseline73-broad.csv);
the current loss table is empty. Nominal coverage also loses zero, but this
bounded regression does not make all unproved floor disappear.

The old 44-cell set contains physically admissible source-body placements:
whole-cell/all-yaw collision explains 33 squares for the source prism and 42
for the box, leaving 11 /2 nonexcluded in that historical audit. Those facts
remain validation evidence; no body-size mask deletes generic floor.
Generic nominal gaps remain **3,496 /3.1464 m²**, and
`full_coverage:false` / **E7 pending** stay explicit.

The original selected residual subset was freshly rerun with the 74-stop
header: all 226 prism and 203 box squares receive continuous 2D LOS
certificates without subdivision. This is not an all-floor 3D, full-body,
central-ROI-depth or recognition guarantee. Prior body/global3D JSONs retain
their old header hashes as history; none is relabeled current. Current complete
body/global3D and actual rendered-camera checks remain outstanding. In particular,
visibility of an upper height band cannot establish the detector's central ROI.

Settling/dwell alone requires
**74 × 8 × (0.5 + 2.0) = 1480 simulated seconds (24 min 40 s)**, before travel,
turning, retries, delayed-processing drain and return. This adds 40 s to the
72-stop baseline and saves 60 s relative to the 77-stop baseline. Actual
mission duration must be measured. A short subset proves only that subset.

## Range and localization conditions

The [new near-range validation](near-range-validation.md) records nine
selected trials at actual camera range approximately **2.610650 m**: three
repeats each of front, side and rear aspect, each with ten source images.
All **90/90** were recognized, accepted by actual search and within 0.5 m
map error; the largest reported aspect maximum was approximately **0.124 m**.
Slight head-top cropping and the on-axis-only scope are retained. These trials
support the conditional **2.7 m radial minimum** and conservative **2.611 m
minimum optical-axis depth**, not arbitrary closer or near-FOV-edge reach.
The original **2.058 m, 0/10-box failure** remains evidence against lowering
the minimum to 2 m. The sensor's 0.3 m clip remains independent.

[Earlier range measurements](detector-range.md) support the conditional 8 m
radial maximum through successful finite side trials beyond 8.5 m. Failed
side trials beyond 11 m prevent treating a favorable long frontal result as
all-aspect reach. The model does not permit rays beyond 8 m because their
optical-axis depth happens to be shorter.

The map cannot establish whole-body visibility at camera height. Body size,
vertical cropping, aspect, partial shelf occlusion, confidence and lighting
can reduce recognition. Turning changes camera direction, not body aspect
from the same location. Unknown placements and partial occlusions still need
actual camera validation.

Localization is conditional too. A retained failed range trial had about
0.590 m person error with about 0.488 m AMCL offset despite recognition in all
processed images. Production localization must use source-image-time TF and
legitimate readiness/recovery checks. Validation-only truth-seeded poses are
not production recovery. Geometry establishes no localization-accuracy pass.

## Reproduce the offline evidence

These C++ checks read the map only: no ROS subscriptions, truth reads, motion,
teleporting or simulator changes. Map origin, resolution and trinary thresholds
are fixed to the course map. Replacing the map requires updating those values.

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  search/test/coverage_map.cpp -o /tmp/coverage_map

# Coarse figure, current waypoints and coarse residual CSV.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --check docs/assets/coverage-plan.svg 5 docs/assets/coverage

# Native cell-center visibility and residuals (figure can stay temporary).
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --check /tmp/coverage-native.svg 1 docs/assets/coverage-fine \
  docs/assets/coverage-metrics.json

# Coarse residuals; native candidate grid; eight phases; tolerance probes.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --audit-gaps docs/assets/coverage-candidate-audit.csv 5 1 8 1

# Native residual diagnostic restricted to exact target clearance >=0.20 m.
# The current74 route has no residual targets above this threshold.
# This filter does not alter the full-floor visibility denominator.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --audit-gaps docs/assets/coverage-body-clearance-audit.csv 1 1 8 1 0.2

# Finite whole-route pose/yaw sensitivity on the coarse target grid.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --sensitivity docs/assets/coverage-pose-sensitivity.csv 5
```

The map/coverage C++ tests cover angular overlap/wrap and bounded heading
error; finite/distinct stops and arrival gates; range versus occlusion;
unknown/corner rejection; clearance erosion; exact-boundary supercover;
person-range annulus and usable optical depth independent of sensor clipping;
candidate audits that
keep near-only views uncredited and actually probe valid far-side witnesses.
They also cover executed-view timing, unique source evidence, pose/speed gates,
single-sector visibility, full-route target checking and mission-file SHA256.
They use synthetic maps and JSON evidence with no person data. The durable
[offline proof tools](coverage-tools/README.md) reproduce the 70/71 failures,
the current 74-stop fixed-witness audit and the three focused visibility certificates.
Their README records exact compile/run commands and the input map SHA256. The [broad replacement audit](coverage-tools/broad-viewpoint.md) records the current reruns and explicit continuous losses. The
[reproduction-check record](assets/coverage-reproduction-checks.json) retains
compiled results, exact numeric comparisons and the interrupted attempt; no
interrupted check is credited as passing evidence.

## Evaluate actual executed camera views

Planned headings must not substitute for recorded execution. The independent
offline replay consumes the final mission JSON's per-view source stamps and
`image_poses`, retaining its SHA256 and `source_identity`. For example:

```bash
mkdir -p setup-logs/coverage
/tmp/coverage_map --executed /path/to/FULL.json \
  /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  setup-logs/coverage/executed.svg 1 setup-logs/coverage/executed
```

It writes `executed-metrics.json`, `executed-coverage.csv`,
`executed-gaps.csv`, `executed-views.csv` and `executed-image-poses.csv` under
the chosen prefix, plus the optional SVG. `-` suppresses the SVG. The metrics
distinguish requested/achieved views and whole waypoints, rejected records,
missing views, accepted source images, full-mode metadata and any recorded
poses below the conservative planning-clearance threshold.

A view earns credit only with at least two unique, nonreused source stamps
and matching image-time poses captured after settling, sufficient simulated
settle/dwell time, stationary speeds, and actual xy/yaw inside the target's
gates. The integer `stationary_through_ns` field is mandatory and must lie
between `settled_after_ns + 2 s` and `completed_ns`; an arrival clock or an
older record missing that field cannot substitute for this endpoint proof. Full-mode targets are checked against the current hardcoded route.
Each accepted image supplies **one actual camera sector** at its recorded
pose/yaw. The evaluator never adds the other seven planned headings to an
actual pose. Coverage is the union of these eligible image sectors, not
recognition or proof that every target appeared in two images.

Actual results remain separate from
[planned metrics](assets/coverage-metrics.json). Invalid/missing evidence earns
no credit; an action success alone earns none. The replay cannot establish
continuous stationary behavior between recorded samples, whole-body visibility
or image-to-person recognition. It always retains `full_coverage:false` and
reports actual gaps rather than automatically issuing a full-coverage pass.

## Historical read-only Nav2 path evidence

These retained checks apply to earlier routes; they do not verify all 74
current legs or any actual transit/scan/home return:

| Historical route/check | Result | Path length before return | Endpoint policy |
| --- | --- | ---: | --- |
| Original 49-stop baseline | 49/49 planner successes | 283.373 m | Later 0.10 m gate not yet enforced |
| Three isolated additions for baseline52 | 3/3 planner successes | 1.770553, 0.790493, 2.446928 m | 0.000 m endpoint errors |
| Former final 52-stop baseline | 52/52 planner successes | 285.941 m | 0.000 m errors; 0.10/0.05 m gates |

See [49-stop per-leg CSV](data/coverage-path-checks-baseline49.csv) and the
[52-stop per-leg CSV](data/coverage-path-checks.csv). Each request used an
explicit hypothetical start at the previous point and called only
ComputePathToPose on simulated time. No motion goals were sent. The original
three tighter additions had been individually checked before entering that
baseline. The current route needs its own path and execution evidence; these
historical results must not be relabeled as a 74-stop pass.
