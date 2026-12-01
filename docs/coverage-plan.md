# Warehouse coverage plan

The current plan has **70 hardcoded C++ stops**, **2.7–8 m radial camera
range**, a separate **2.611 m minimum optical-axis usable depth**, **1.25 rad
horizontal FOV** and **at least 0.45 m conservative mapped goal clearance**.
The new near bounds come from the [near-range validation](near-range-validation.md),
not from a coverage-percentage adjustment. The sensor's 0.3 m depth clip
remains a separate constraint.

At exact planned poses the route sees all **1,156,916 reachable safe-floor
cell centers** in the native 0.03 m map. **3,512 known-free edge-floor cell
centers remain unseen**, corresponding to **3.1608 m² sampled gap area** and
99.7531% all-known-free visibility. Full coverage remains **partial/unproven**;
edge floor stays in the denominator. These are geometry results, not person
recognition, localization accuracy or completed-mission results.

The plan is in [coverage_plan.hpp](../search/include/search/coverage_plan.hpp),
the [waypoint CSV](assets/coverage-waypoints.csv) and the
[native metrics JSON](assets/coverage-metrics.json). The scan policy remains
**eight headings 45° apart**, with image-time pose/evidence gates. Mission
execution and home return need separate runtime evidence.

![Ordered warehouse viewpoints and remaining gaps](assets/coverage-plan.png)

The [SVG](assets/coverage-plan.svg) preserves numbered stops, first headings,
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

All **70/70** exact goals are in the cleared connected component. The minimum
conservative goal clearance remains **0.458786797 m**. The offline ordered
four-connected distance is **384.420 m before return**, plus **2.220 m** to
the nominal ordering seed, compared with 392.400 m total for the former
77-stop ordering. These are map-grid distances, not Nav2 paths or observed
robot travel. Actual paths, achieved poses and view completion require their
own evidence.

The [comparison CSV](assets/coverage-comparison.csv) retains the earlier
45/49/52/76/77-stop models and the current 70-stop result. Its historical
0.3 m optical floor was sensor clipping only; the current usable optical
floor is 2.611 m. The
[52-stop map](assets/coverage-plan-baseline52.png) and
[77-stop/minimum-3.2 map](assets/coverage-plan-baseline77-min3_2.png), with their
SVG/waypoint/gap artifacts, remain explicitly historical. The
[refinement-pool CSV](assets/coverage-refinement-pool.csv) records the current
120 candidates, their origins and final stop numbers.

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
| Native 0.03 m, all known-free | 1,418,780 / 1,422,292 | 99.7531% | **3.1608 m²** |
| Native 0.03 m, reachable safe | 1,156,916 / 1,156,916 | 100.0000% | 0.0000 m² |
| Native 0.03 m, edge/disconnected | 261,864 / 265,376 | 98.6766% | **3.1608 m²** |
| 0.15 m, all known-free | 56,818 / 56,912 | 99.8348% | **2.1150 m²** |
| 0.15 m, reachable safe | 46,231 / 46,231 | 100.0000% | 0.0000 m² |
| 0.15 m, edge/disconnected | 10,587 / 10,681 | 99.1199% | **2.1150 m²** |

Use the native-grid result for final geometric status. The coarser grid skips
thin strips and isolated cells. Even native cell centers sample continuous
floor: 2D point visibility does not prove full-body visibility, framing,
recognition, localization accuracy or robust execution coverage.

The final route loses **zero** native targets visible from the former
77-stop/minimum-3.2 plan and gains **476** additional native targets. The old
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

Of 3,512 native misses, **587** become visible only if the usable radial and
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

All four are now visible from the required geometry-only viewpoint
**`(-9.145,19.745)`, first heading `3π/16`**, with a **0.05 m xy gate**.
For each target, the **same intended heading** remains visible at the planned
point plus eight 0.05 m displacement directions, each with heading errors
-10°, 0°, +10°: **108/108 target/probe cases pass**, including the 2.611 m
optical floor. Minimum probed camera range is **2.705605 m** and minimum
optical depth **2.661194 m**. The
[fixed-heading probe CSV](assets/coverage-near-pocket-probes.csv) records every
case. These finite probes are not proof for all continuous poses or future
body aspects.

The viewpoint's conservative nominal clearance is **0.458787 m** and exact
nominal clearance **0.465 m**. Its permitted 0.05 m position disk includes
probes with exact clearance **0.415 m**, below the 0.45 m planning margin.
Thus visibility robustness does **not** certify clearance throughout the
arrival gate. Nav2/costmaps, actual pose checking and observed execution remain
necessary; nominal goal clearance must not be described as an entire safe
0.05 m disk.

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

There are **37 tight goals with 0.05 m actual xy gates** and **33 ordinary
goals with 0.25 m gates**. Purple rings identify the tight goals. Action
success or a computed path endpoint does not establish arrival within these
gates; actual map pose, stationary state and source-image timing must be
checked. Goal clearance does not imply clearance throughout a tolerance disk,
as the near-pocket example demonstrates.

The [27-case sensitivity CSV](assets/coverage-pose-sensitivity.csv) perturbs
every stop to its center or eight directions at its own xy tolerance, with
common yaw shifts -10°, 0°, +10°, then rechecks 0.15 m targets. Across these
finite cases, all-free visibility ranges **56,738–56,818 / 56,912** and safe
visibility **46,217–46,231 / 46,231**. Thus permitted pose errors can uncover
**14 coarse safe targets (0.3150 m²)** despite complete nominal safe coverage.
One common-direction probe places **three goals** below 0.45 m conservative
mapped clearance. These are diagnostic perturbations, not alternative safe
routes or observed controller errors. Independently varying errors and
localization drift may be worse. Nominal coverage cannot be promoted to
robust execution coverage merely by checking current gates.

Settling/dwell alone requires
**70 × 8 × (0.5 + 2.0) = 1400 simulated seconds (23 min 20 s)**, before
travel, turning, retries, delayed-processing drain and return. This saves
140 s relative to the former 77-stop plan's 1540 s; the 52-stop baseline's
budget was 1040 s. Actual mission duration must be measured. A short subset
proves only that subset.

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
# The final70 route has no residual targets above this threshold.
# This filter does not alter the full-floor visibility denominator.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --audit-gaps docs/assets/coverage-body-clearance-audit.csv 1 1 8 1 0.2

# Finite whole-route pose/yaw sensitivity on the coarse target grid.
/tmp/coverage_map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  8 --sensitivity docs/assets/coverage-pose-sensitivity.csv 5
```

The twelve standalone C++ tests cover angular overlap/wrap and bounded heading
error; finite/distinct stops and arrival gates; range versus occlusion;
unknown/corner rejection; clearance erosion; exact-boundary supercover;
person-range annulus and usable optical depth independent of sensor clipping;
candidate audits that
keep near-only views uncredited and actually probe valid far-side witnesses.
They also cover executed-view timing, unique source evidence, pose/speed gates,
single-sector visibility, full-route target checking and mission-file SHA256.
They use synthetic maps and JSON evidence with no person data.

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
gates. Full-mode targets are checked against the current hardcoded route.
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

These retained checks apply to earlier routes; they do not verify all 77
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
historical results must not be relabeled as a 77-stop pass.
