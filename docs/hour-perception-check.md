# Actual stationary and turning perception check, 2026-12-02

The final hour produced a real confirmed person and actual RViz marker evidence.
It did **not** complete autonomous warehouse search, home return, coverage or
full acceptance. Source was
`d7a069b7a8c2c703fc39720d019685d9112e17e747b225e27687180854cbdd2b`.
The preceding range12 mission failed; this narrow perception demonstration does
not relabel it or the earlier failed missions.

Root declared a numerical check before capture: the first10 distinct
post-warmup source images at a stationary pose must contain at least8 person
detections and8 actual localizations with XY error≤0.5m, plus confirmation from
at least2 distinct sources and a stable map marker. This is a selected fixture
check, not a general reliability estimate. Detector/search confidence remained0.5,
YOLOv8n CPU inference640 at320×240 source resolution and nominal2Hz.

Two private validation-only fixtures used the same cached standing source at
`(2.12,-17.3,0)` with different orientations. Root inspected their actual source
images; both bodies were framed. Fixture truth never entered detector, Search
goals or localization. Main scenario catalog and default people were preserved.

| Actual capture | First10 recognition | First10 localizations | Result |
| --- | --- | --- | --- |
| `20261202-hour-positive-stationary-01`, yaw0, side-on |0/10 |0/10 |**FAIL**, retained |
| `20261202-hour-frontal-stationary-01`, yaw−π/2 |10/10 |10/10 |Meets this selected conditional check, subject to crosscheck limits below |

Both roots are under `/tmp/cse180-validation/`. Side-on camera recording saved203
empty processed RGBs. Frontal saved197 nonempty processed RGBs. Each camera
recording passed with no drops; all saved PPM hashes and exact detection/RGB
header joins were checked. This observed orientation dependence is a detector
limitation. A negative side-on image is not a depth-localization failure.

The frontal first10 sources are702.402–706.902sim seconds. Each contains one
person box, confidence0.878943622. Actual Search logs for those exact stamps
report zero depth-time difference, valid central ROI793/800pixels, finite
map points approximately`(2.060,-17.375,0.863)`, ID0 and distinct image counts13–22,
all confirmed. Their logged XY error to the independently verified static fixture
root is approximately0.096m. Points are logged to3decimals; the maximum XY
rounding uncertainty is0.000708m. Z is the camera-localized body point and is not
scored against the fixture's ground-level root.

All10 selected sources have bracketing native robot samples proving physical
stationarity; the first source-history motion record is later,711.900sim seconds.
They were not selected from the turning interval. **Raw capture started late**:
raw odometry begins704.196s, so four early selected sources lack contemporaneous
raw-odom proof. Source-history accepted records begin703.902s, covering the last7
selected sources. The JSON explicitly marks missing early raw depth/odom checks;
it never substitutes nearest data. Runtime Search's source-stamped depth/support
logs remain the evidence for those unavailable raw crosschecks. Native physical
stationarity, real source RGB and actual source-stamped observations support the
selected check; a complete independent raw replay of all10 is not claimed.

After actual confirmation, root executed collision-checked MRTP Spins of
`+0.2617993878` and`−0.2617993878`rad. Both workers accepted and returned success
with exit0. Source-history recorded152 accepted positive box headers, exact
image-time TF, matched depth, no source rejections and no invalid markers.
The observed marker namespace/ID remained`confirmed_people:0` in map. Root's
actual restarted/zoomed RViz screenshots show map, localization and the green
person marker. Original failed/stale GUI screenshots were retained; marker-topic
publication alone is not being called a GUI test. Additional GUI motion capture
is separate from the selected10-image criterion.

Raw/native/camera/driver exits were0 in both runs. **Source-history exit1 and
overall/A4false remain failures**: AMCL became stale during the stationary
collection. Frontal narrower motion-source contract was true, observed source
rate2.000053Hz and arrival-age median0.300/P950.357/max0.399sim seconds.
A later fresh-AMCL followup reported pass/A4true but also
`all_inputs_available:false`, AMCL age19.2s and one missing-depth rejection.
Those contradictory availability flags do not close A4 or B3 acceptance.

An offline source-body check used the exact pinned male collision prism and
cached fixed warehouse geometry. At both exact fixture yaws, all5976 fixed
surface triangles were separated, with zero nonseparated triangles and no
interior membership/ray disagreement. Cylinders were enclosed by conservative
outer144-gons; separation projection lower bounds were2.489017m and2.627784m.
This is model-specific separation against that cached fixed scene, not universal
human clearance, a whole-cell proof, or a claim about every runtime object.
Actual fixture placement/removal remains in root's private owned-ID ledger.

[Evidence JSON](data/hour-perception-check.json) preserves both original protocols,
first10 exact sources/boxes/confidences, native/available raw-odom stationarity,
available exact raw depth ROI checks, runtime observations/rejections, actual
collector flags, marker evidence, Spin results, model/body checks and immutable
hashes. Search logs were copied into fixed prefixes through each camera's final
source stamp while GUI Search could still run; a growing live log was not hashed.
Only closed compressed recordings were read, with a new offline decompressed
copy. No production source, thresholds, native-pose initialization or waypoints
were changed by this analysis. Full mission and coverage acceptance remain open.
