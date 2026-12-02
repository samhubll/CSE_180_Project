# Exact scan replay and proposed 8 m health domain

The recorded full-range scan-health failures persist when rays are projected
using the native robot pose. The two recovery triggers have small measured
base-pose errors and about 0.252° body tilt. This supports a separately tested
**8 m input-domain change** for scan health; it does not prove a successful
mission, person accuracy or an equivalent acceptance contract.

The actual source-`66819309…` run **credited 8/8 views but failed return home**
with `localization_recovery_wall_timeout` after **261.556114 wall seconds**.
The [compact evidence](data/scan-health-range-review-20261202.json) preserves
that failure, all 53 source records, both range results, frame assumptions and
**56 source/raw/derived artifact hashes**. No production setting changed in
this replay.

## Actual recorded inputs

Run: `/tmp/cse180-validation/20261202-health-replay-01`.
Its declaration at **2026-12-02 00:53:59 UTC** specifies the existing legitimate
stopped state after the previous failed transit, four no-motion localization
refreshes without a supplied pose, one waypoint/eight views and raw recording.
This was not a fresh-world or truth-seeded start. Code/profile remained
unchanged during the run.

The finalized SQLite bag contains laser scans, TF/static TF, map, clock,
odometry, AMCL, command velocity and mission status; its integrity check is
`ok`. The C++ native recorder retains **16,088 exact-root poses /5,722,818
bytes**, covers the complete mission interval and passes its recording-only
checks. Its metadata explicitly preserves `mission_status:failed`.
The independent **90-wall-second** source cohort passes A4/B3 on **138
processed arrays, all empty**. This says nothing about uninspected later
detector arrays or person-localization accuracy; the mission reports zero
confirmed people.

## Exact-source replay

Selection includes every logged `scan_map_quality` source, logged
`scan_quality` source (including recovery/no-motion records), and final scan
source: **53 distinct stamps**, including startup and recovery. It is a
post-hoc, correlated selection, not all received scans or a reliability cohort.

The existing [decoder](validation-tools/decode-scan-motion.rb),
[source-time geometry helper](validation-tools/pair-scan-motion.rb) and
[C++ evaluator](validation-tools/scan-motion-quality.cpp) use actual recorded
ranges/header stamps and static transforms. Native/odom interpolation requires
both brackets within **0.05 simulated seconds**. Recorded map←odom uses its
actual, potentially wider source brackets without extrapolation. No latest TF
substitute is used. The course map=world assignment and rigid lidar mount
`(-0.04,0,0.192915)` are explicit assumptions. Native physical reprojection uses
the full native quaternion; virtual reprojection uses the recorded planar TF.

All **53** full-range replays reproduce the original logged **support and P90
exactly**. The software cap is 30 m, but recorded `LaserScan.range_max` is
**20 m**, making the effective full range **20 m**.

| Actual recovery-trigger source (sim s) | Map/world XY /yaw error | Full virtual P90 /support | Full native-physical P90 /support | ≤8 m virtual median /P90 /support |
| ---: | --- | --- | --- | --- |
| 876.402 | 0.024112 m /0.000517 rad | 0.981838 m /92 | 0.994264 m /81 | 0.030 m /0.060 m /69 |
| 1019.202, returning home | 0.067639 m /0.002834 rad | 0.570000 m /81 | 0.552426 m /80 | 0.030 m /0.060 m /61 |

Native-physical ≤8 m results are **median 0.060 m /P90 0.090 m**, with
support **58/59**, respectively. At the first trigger, pitch/total up-vector
tilt is **−0.251284° /0.251284°** and roll is **1.30×10⁻⁸°**. At the home
trigger they are **−0.251996° /0.251996°**, roll **−1.87×10⁻⁸°**. Physical
endpoint heights are **0.120–0.215 m**; neither scan has endpoints within 1 cm
of the floor. Large base-position error, yaw error, roll or floor returns do
not explain these two full-range failures. Detailed far map/scene/sensor-model
fidelity has not been separated.

## What changes at 8 m

Filtering uses only actual laser range, independent of native truth. It changes
the evaluated spatial domain from `min(range_max,30 m)` to
`min(range_max,8 m)`. **That is a domain change**, even though median ≤**0.2 m**,
P90 ≤**0.5 m**, and at least **40 known finite hits** remain identical.
The proposed outer bound follows the [conditional 8 m coverage-planning
assumption](detector-range.md#coverage-assumption-and-remaining-limits), informed
by controlled side-recognition trials. It is not a proven warehouse-wide
localization radius.

Of the 53 selected sources, **17 change rejected→healthy** and **36 remain
healthy**. None becomes unsupported; ≤8 m virtual support is **61–126**
(full-range support 80–143). Across the selected pairs, maximum map/world
errors are **0.165738 m /0.043655 rad**, and maximum body tilt is **0.255786°**.
Native-physical projection rejects **30/53** at full range and **0/53** at
≤8 m. These are replay classifications, not newly executed robot behavior.

The full 20 m results remain diagnostic evidence rather than being deleted or
retroactively marked passed. Earlier replayed fresh02 scans with **0.516–0.531 m
map XY errors** were healthy under **both** domains: scan agreement cannot
certify absolute pose or person accuracy. The older aggressive-motion scan at
37.002 s remains rejected at 8 m (physical pitch −5.133°, P90 2.980 m), so this
domain choice does not make every recorded failure green. Those cross-run
checks do not constitute a controlled reliability comparison.

Any implementation needs fresh declared mission/home trials and full-route
support checks. **0.5 m person scoring, pose/covariance gates, timestamp-matched
depth, image-time TF and confirmation rules remain required.** No person
accuracy or full-warehouse support/coverage claim follows from this replay.

## Retained reproducibility evidence

`/tmp/cse180-health-replay-01-offline/run.sh` records the exact decode,
53-source selection, geometry pairing, range filtering and C++ replay commands.
`selected-sources.json`, decoded map/TF/scans, both paired geometries,
`metrics-full.json`, `metrics-8m.json`, `comparison.json`, logs and exit files
are retained and hashed. Repeat into a **new output directory**; existing tools
refuse overwriting evidence. The evaluator is standalone C++17 using
`search/src/localization_quality.cpp`; it needs no ROS runtime or production
workspace build. Its actual executable hash is retained separately from the
observed source/header hashes; this older executable embeds no source hash.

The failed live mission and complete full-range metrics stay unchanged. A
future 8 m live result must have its own declaration, source identity and
acceptance evidence.
