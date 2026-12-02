# Reproduce the geometry-only coverage evidence

Run these commands from the repository root. These are standalone C++17
analyses, with no ROS subscriptions/actions, simulator access, person truth,
recognition claims or Git operations. They use the existing header-only
`nlohmann/json.hpp` dependency and include the frozen offline map implementation
with its command-line entry point disabled. No CMake targets are needed.

The evidence uses this exact course map:

```bash
sha256sum /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm
# 934ce2ca1feacc2216b68142349c6ebb3e46cc7c76fd80a9c2d2a6fb85ba7ff7
```

The map model has 0.03 m resolution, origin `(-15.1,-25)`, opaque occupied and
unknown cells, conservative robot-goal clearance at least 0.45 m, camera rear
offset 0.0596 m, radial range 2.7–8 m, usable optical depth at least 2.611 m,
sensor clipping at 0.3 m and horizontal FOV 1.25 rad. A replacement map needs
matching model metadata and fresh analysis; passing a different filename does
not establish those conditions.

Keep generated output outside the source tree. The examples use:

```bash
mkdir -p /tmp/cse180-coverage-proof-repro
```

## Retained common-error counterexamples: 70 versus current 74 stops

`pose-counterexamples.cpp` evaluates the reachable safe target grid at 0.15 m.
It tests the center and eight position directions at each waypoint's own xy
limit, with a common yaw error of -10°, 0° or +10°: 27 route scenarios. It
exports the union of missed safe target samples and prints per-scenario counts.
These common errors do not represent every combination of independent errors.

The historical fixture headers are deliberate compile-time overrides, not
production routes. Put the fixture include directory **before** `search/include`:

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  -Idocs/coverage-tools/baseline70 -Isearch/include \
  docs/coverage-tools/pose-counterexamples.cpp -o /tmp/coverage_counter70
/tmp/coverage_counter70 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/counter70 \
  > /tmp/cse180-coverage-proof-repro/counter70-summary.txt

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/pose-counterexamples.cpp -o /tmp/coverage_counter74
/tmp/coverage_counter74 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/counter74 \
  > /tmp/cse180-coverage-proof-repro/counter74-summary.txt
```

Expected: the 70-stop fixture has a worst-case 14-sample safe gap and 22
unique counterexample targets; the current 74-stop route has zero safe misses
in all 27 cases. The retained baseline is
[coverage-safe-counterexamples-baseline70.csv](../assets/coverage-safe-counterexamples-baseline70.csv).
Output names end in `-counterexamples.csv`; a header-only result means no
counterexamples in this declared finite audit.

## Stronger fixed-waypoint/fixed-heading finite audit

`fixed-witness-audit.cpp` requires one fixed waypoint and one fixed intended
heading per target to remain visible at **all 27 of that view's own position/
yaw probes**. It uses `single_view_visible`, rather than adding the other
seven headings to a pose. This is stronger than a common error applied to the
whole route. It remains a finite 0.15 m target/pose/yaw audit.

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  -Idocs/coverage-tools/baseline71 -Isearch/include \
  docs/coverage-tools/fixed-witness-audit.cpp -o /tmp/coverage_fixed71
/tmp/coverage_fixed71 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/fixed71 \
  > /tmp/cse180-coverage-proof-repro/fixed71-summary.txt

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/fixed-witness-audit.cpp -o /tmp/coverage_fixed74
/tmp/coverage_fixed74 /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/fixed74 \
  > /tmp/cse180-coverage-proof-repro/fixed74-summary.txt
```

Expected: the 71-stop fixture covers 46,223/46,231 safe targets and leaves
[eight west-aisle counterexamples](../assets/coverage-strong-safe-counterexamples-baseline71.csv).
The current 74-stop route covers 46,231/46,231. Outputs are `-gaps.csv` and
`-witnesses.csv`; the current committed
[summary](../assets/coverage-strong-safe-summary.json),
[gaps](../assets/coverage-strong-safe-gaps.csv) and
[witnesses](../assets/coverage-strong-safe-witnesses.csv) are separate from
actual mission evidence.

The immediate predecessor's 72-stop header is retained at
`docs/coverage-tools/baseline72/search/coverage_plan.hpp`. Add
`-Idocs/coverage-tools/baseline72` before `-Isearch/include` to reproduce that
historical route without editing production. Its original 3,512 native gaps,
map, metrics and proof record have explicit `-baseline72` asset filenames.
The historical tight73 native audit gained three points and retained 3,509
gaps. The broad73 predecessor gained 13 more nominal centers and retained 3,496 gaps,
but lost 44 continuous certificates. The current restored74 route retains
all broad73 views and repairs those 44 losses with one ordinary-gate view;
the 3,496 generic nominal gaps remain.

## Southern counterexample view

The search below reproduces the selected ordinary viewpoint `(1.95,-20.7)`,
first yaw 0, xy limit 0.25 m, from the 22 map-only counterexample targets. The
70-stop fixture preserves the original last stop used for its insertion-cost
ranking. That ranking is a local Euclidean heuristic, not a Nav2 path result.

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic \
  -Idocs/coverage-tools/baseline70 -Isearch/include \
  docs/coverage-tools/south-view-search.cpp -o /tmp/coverage_south_search
/tmp/coverage_south_search /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/south \
  docs/assets/coverage-safe-counterexamples-baseline70.csv \
  > /tmp/cse180-coverage-proof-repro/south-search-summary.txt

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/south-view-certificate.cpp -o /tmp/coverage_south_certificate
/tmp/coverage_south_certificate /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/south \
  /tmp/cse180-coverage-proof-repro/south-probes.csv \
  > /tmp/cse180-coverage-proof-repro/south-certificate-summary.txt
```

Expected: 594/594 finite target/probe cases are visible using a fixed intended
heading per target, and 22/22 point certificates pass. The second tool bounds
radial range, optical depth and both FOV half-planes over the complete 0.25 m
position disk and ±10° yaw interval. It checks every opaque map-cell rectangle
for intersection with a conservative camera-origin fan. The committed
[probes](../assets/coverage-safe-counterexample-probes.csv) and
[bounds](../assets/coverage-safe-counterexample-bounds.csv) preserve the results.

## Near-pocket and west-aisle certificates

Both generators accept `MAP.pgm OUTPUT_DIRECTORY`, create the output directory,
and use only the stated geometry fixtures. Run from the repository root so
their documented fixture paths resolve.

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/pocket_certificate.cpp -o /tmp/pocket_certificate
/tmp/pocket_certificate /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro

g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/west_certificate.cpp -o /tmp/west_certificate
/tmp/west_certificate /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro
```

The shared implementation is [pocket_proof_common.cpp](pocket_proof_common.cpp).
Outputs include finite and dense probe CSVs, analytic bounds JSON and LOS
CSV. Dense CSVs are generated local diagnostics, not claimed committed files.
The JSON records its sources, map hash, fixture and artifact paths.

| Certificate | View and xy gate | Finite probes | Dense probes |
| --- | --- | ---: | ---: |
| [Near pocket](../assets/coverage-near-pocket-bounds.json) | `(-9.121,19.739)`, phase 3π/16, 0.03 m | 108/108 | 59,204/59,204 |
| [West aisle](../assets/coverage-west-view-bounds.json) | `(-11.75,-15.5)`, intended π/2, 0.25 m | 216/216 | 118,408/118,408 |

Dense checks use the center plus 360 boundary directions and 41 yaw samples.
The generators also derive full-disk range/optical/FOV bounds. Distance to the
union of blocked rectangles is 1-Lipschitz, so nominal exact clearance minus
xy tolerance bounds the entire disk. Every possible camera origin lies in a
disk of radius `xy_tolerance + 2*0.0596*sin(yaw_tolerance/2)` around the nominal
camera. A circumscribed 128-gon contains that disk; its convex hull with each
target is tested against opaque cell rectangles, including boundary touches.
The pocket generator retains the failing 0.05 m alternatives rather than
crediting them.

These certificates cover only the declared 2D target points under fixed map,
calibration and pose-error assumptions. They do not prove actual navigation,
localization accuracy, continuous whole-floor coverage, whole-body visibility
or recognition. The main planned metrics intentionally retain
`full_coverage:false` and all known-free boundary samples in the denominator.

## Native nominal coverage and actual execution

`route-details.cpp` regenerates the per-goal nominal/exact/whole-disk lower
bounds and four-connected travel totals using the same map implementation:

```bash
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Isearch/include \
  docs/coverage-tools/route-details.cpp -o /tmp/coverage_route_details
mkdir -p /tmp/cse180-coverage-proof-repro/details
/tmp/coverage_route_details /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm \
  /tmp/cse180-coverage-proof-repro/details
```

Expected current results: 74 stops; 36 xy gates of 0.05 m, one of 0.03 m and
37 of 0.25 m; minimum conservative nominal goal clearance 0.458786797 m;
388.320 m grid travel before nominal return plus 0.780 m to the ordering seed.
The broad stop 4 has exact nominal clearance 1.395 m; its complete 0.25 m
disk has exact clearance at least 1.145 m. The restored ordinary stop 6 at `(5.525,0.245)`, first yaw π/4, has exact
nominal clearance 1.695 m and accepted-disk lower bound 1.445 m. Its former
tight/zero-phase version is retained in baseline73-shelfedge-xy03 artifacts. The original
0.05 m gate and its affected assets remain explicit `-baseline73-xy05`
artifacts; no coordinates or intended headings changed. These
distances are offline four-connected grid lengths, not observed travel,
Nav2 paths or a hardcoded production home pose.

The primary tool and its exact commands remain in
[coverage-plan.md](../coverage-plan.md#reproduce-the-offline-evidence). Native
nominal visibility is evaluated at 0.03 m; the stronger whole-route audit above
uses 0.15 m target spacing and must not be relabeled as a native continuous
certificate. Planned visible native targets were unchanged between 70 and 72
stops; the former tight73 route gained three native targets over both. The broad73
replacement gains 13 more and loses no nominally visible native centers;
this is not robust no-loss. Recorded
image-time execution requires the separate `--executed` replay,
including mandatory integer `stationary_through_ns`, matching mission SHA256
and source identity. No planned or synthetic proof substitutes for a full run.

The [source-body audit](body-occupancy.md) and
[conditional joint-cell proof](joint-cell-proof.md) separately test the
remaining native map misses against pinned source collision bodies and
continuous target/source-pose bounds. Their model-specific scope does not
certify recognition, actual imagery, the entire continuous map or E7 PASS.

The later [global whole-cell audit](global-cell-audit.md) explicitly checks the
previously nominal-visible cells too. Its 2D and conditional 3D residues remain
unproved; an upper body-height band does not establish central-ROI depth.
Portable C++/Ruby sources, dependencies, commands, pinned virtual-TF producer
sources and concise hashed results are linked there. This docs-only audit
does not alter the frozen route, issue E7 PASS or remove original map gaps.

The [historical broad73 audit](broad-viewpoint.md) records 44 lost and one gained
continuous 2D certificate despite nominal improvement. The
[current restored74 audit](restored-viewpoint.md) records zero losses and
44 gains versus broad73, leaving 38,192 cells unproved by the continuous test. Historical body/global
3D records retain their original header hashes and are not current-route proofs.
