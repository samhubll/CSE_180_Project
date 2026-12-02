# Prospective physically separated close-pair diagnostic

The E6 diagnostic is prospectively reassigned to
`close-pair-frontal-separated-v2` before any live pair trial. The original
`close-pair` object remains unchanged and UNRUN in the catalog; no failed live
result is being relabeled. Required added-person success scenarios, the 0.5 m
scoring tolerance, two-image confirmation and 0.6 m merge rule are unchanged.
Only E6's scenario reference changes in the requirement matrix.

The original two male roots were 0.4 m apart along Y at yaw 0. They positively
interpenetrate: world point `(-4.9,-8.85,0.9)` lies strictly inside both exact
closed convex collision bodies, with minimum normalized halfspace margin
**0.049005 m** across all twelve planes. This is a shared interior witness,
not merely overlapping bounds or an inconclusive SAT result. Native creation
of static overlapping models would not make that a physically valid setup.

The replacement uses the unchanged pinned MaleVisitorOnPhone source at
`(-5,-9,0)` and `(-4.45,-9,0)`, both yaw `−π/2`: **0.55 m** root separation.
Full source-body SAT certifies mutual separation of at least **0.048779 m**.
Both exact bodies are separated from all 44 fixed source primitives and 3,192
warehouse triangles, with no mesh containment; their minimum primitive
projection gaps are 1.747784 m and 1.197784 m. These are source collision results,
not rendered silhouette, camera visibility, recognition or map-point accuracy.
Ten inherited pure geometry checks and 13 synthetic fixture planner/native
verification checks passed. No live fixture, detection or merge was measured.

Root first removes the owned frontal fault fixture and both owned E7 fixtures
using their respective ID-ledger helpers, while all goals are terminal and the
robot is stopped. Verify unchanged default person IDs/poses and no remaining
private people. Spawn only the two new names with the private pinned-source
helper. Verify actual root poses/IDs and body eligibility before interpreting
real source RGB/depth. The new catalog scenario inherits `default-world`, so
independent scoring accounts for all four people; real default tracks are not
called false positives, and defaults unseen during this one-stop diagnostic
remain explicit misses. Pair-specific matches/misses are additionally reported.

Use existing route 18/index 17, selected from warehouse geometry, and unchanged
C++ Search/perception. The existing long-view validation variant can collect
20 distinct qualified images per heading at this stop with unchanged geometry,
source-time TF/depth and confidence gates. Its distinct variant identity and
production parent 713 must remain explicit; it is not a production full mission.
Capture all empty/nonempty arrays, actual boxes/confidences, central-ROI valid
counts/fractions, matched depth/source TF, image-time pose and actual track/marker
updates. Prearm the reviewed raw/native/camera collectors and use the existing
owned cleanup/stop/restoration safeguards.

Attribute an observed merge only when at least two distinct real images each
contain **two genuine NN boxes**, both yield finite valid source-time map points,
and their actual horizontal separation is below 0.6 m. Then report actual stable
track IDs, distinct-image counts, final estimates and one-to-one matches/misses/
extras. One NN box, NMS loss, occlusion or insufficient central depth is an
inconclusive merge test, not evidence that Search merged two localizations.
A diagnostic score is not expected to produce the scorer's required-full-search
PASS; retain its actual exit, missing people and limitations without alteration.

The [source geometry record](data/close-pair-v2-pretest-geometry-20261202.json)
pins actual offline inputs and separates them from all pending runtime evidence.
Private root commands/protocols are prepared at
`/tmp/cse180-e5-e6-prep-20261202/README.md`; they have not been executed here.
The catalog SHA changed, so a NEW future full-capture freeze must pin the actual
updated catalog; the older frozen draft remains unchanged and NOT READY.

The private runtime preparation was initially bound to historical source 713.
Root subsequently began a focused production correction; its candidate build,
qualification and owner/variant rebase are required before these wrappers run.
All private root-review flags remain false. The prospective geometry/scenario
amendment is not validation of that new candidate.
