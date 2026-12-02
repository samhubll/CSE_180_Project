# Scan health: use all measured rays

Source `63c5a679dcef98aef4a7da2707b3782937031fc6c1fd53eb9c42bdf57fda762e`
uses every actual LaserScan range index for scan/map health. The previous
`max(1,N/180)` stride discarded alternate measurements from this 360-ray
sensor. Closed prospective replay makes **80/80 logged sources** and
**29/29 dense tail sources** healthy under the retained limits. New live
16-view/home repetitions and the combined 1.25 target-rate trial remain
**UNVERIFIED in this packet**.

The [evidence JSON](data/scan-ray-sampling-20261202.json) pins the source,
separate replay helper, closed inputs/results, successful build and saved
deployed artifacts. The [all-ray helper](validation-tools/pair-scan-motion-all-rays.rb)
is versioned separately; the original decimated helper and its old results
remain unchanged. The TMP low-support recovery patch was **not applied**:
unsupported scans still fail the existing health policy.

## Actual measurements and replay scope

The original source `a7faeef7…`,
`20261202-translation-noise-01/trial-01`, completed all 16 required views,
then **failed** `scan_map_localization_consistency` during return home.
Stopped motion and cleanup were recorded; home was not verified. Its mission
and driver exits remain 1. Recorder, native, camera and source-safety exits
were 0. Replaying denser samples does not repair that mission outcome.

| Closed cohort | Original decimation | All measured rays |
|---|---|---|
| 80 distinct logged quality sources, 78.600–470.202 s | 79 healthy; one unsupported | 80 healthy; minimum support 77; maximum median/P90 0.15/0.33 m |
| Trigger source 470.202 s | Support 38; median/P90 0.06/0.18 m | Support 77; median/P90 0.06/0.15 m |
| Dense tail, 469.500–472.302 s | No healthy source after stopping | 29/29 healthy; support 69–85; maximum median/P90 0.12/0.21 m |
| Ten tail sources with nearest recorded odom twist exactly zero, 471.402–472.302 s | Unsupported | 10/10 healthy; support 71–73 |

The 80 sources are logged roughly every five simulated seconds, not every
processed quality update. The dense tail adds a finite interval around the
failure. Zero odom here describes saved nearest-source samples, not an
independent runtime stop-observer acceptance test.

Replay uses the same actual scan headers, map and recorded source-time TF
brackets, each at most 50 ms away. Only ray-index selection changes; the
same C++ distance-field evaluator computes residuals. Native-truth variants
are separate offline diagnostics. The `virtual` results in the table use
recorded map/odom TF, without native poses as production inputs.

## What changes, and what stays bounded

Each observed scan contains 360 measured indices. Its angle increment is
0.017493036 rad, approximately 1.0023 degrees, with a final indexed angle
6.279999796 rad. Directions are distinct; the wraparound gap is approximately
0.003185511 rad. The new loop adds no duplicates or interpolated ranges.
Equal per-ray weighting retains a small angular seam-density difference;
there is no claim of uniformly spaced independent evidence around a circle.

The input cap remains 20,000 rays. Range filtering remains the actual sensor
interval and 8 m health domain; this sensor reports range minimum 0.164 m
and maximum 20 m. The full-range diagnostic remains separate from readiness.
Median ≤0.20 m, P90 ≤0.50 m, at least 40 supported hits, source freshness,
exact scan-header-time production TF, the 0.5-sim-second evaluation interval,
bounded scan history/queue and all person/view/home gates remain unchanged.
The sensor reports zero time increment and scan time; existing one-transform
scan handling gains no new deskew guarantee from this change.

Forty denser rays do **not** represent the same angular extent or independent
information as forty decimated rays. Neighboring rays and map cells are
correlated. Extra real endpoints legitimately change quantiles; unchanged
numeric thresholds do not establish unchanged statistical confidence,
localization accuracy or warehouse coverage.

For this sensor endpoint enumeration doubles from 180 to 360. The 20,000-ray
cap still bounds work and vector sizes, but a hypothetical maximum-size
input now enumerates about 111 times the old approximately-180-ray target.
No runtime processing-time or latency benchmark was measured in this replay.
New live evidence must retain source ages, processing rate, TF waits, queue
losses and clock/stop behavior; offline health is insufficient.

## Reproduce without opening an active recording

Use the pinned finalized decoded inputs and a new output directory. The
following reruns the geometry helper and the local-range evaluator; it does
not launch ROS or execute a mission:

```bash
repro_dir=$(mktemp -d /tmp/cse180-rays-repro.XXXXXX)
cp /tmp/cse180-translation-noise-trial-01-offline/all360/decoded/bag-{decoded,grid}.json "$repro_dir/"
ruby docs/validation-tools/pair-scan-motion-all-rays.rb "$repro_dir"
ruby -rjson -e '
  j=JSON.parse(File.read(ARGV[0]))
  j.fetch("records").each do |r|
    e=r.fetch("endpoints"); keep=e.each_index.select{|i|e[i].fetch("range")<=8.0}
    %w[virtual native_planar native_physical].each{|k|r["hits"][k]=keep.map{|i|r["hits"][k].fetch(i)}}
    r["endpoints"]=keep.map{|i|e[i]}
  end
  File.write(ARGV[1],JSON.pretty_generate(j)+"\n")
' "$repro_dir/paired-geometry.json" "$repro_dir/local8.json"
g++ -std=c++17 -O2 -I search/include \
  docs/validation-tools/scan-motion-quality.cpp search/src/localization_quality.cpp \
  -o "$repro_dir/scan-motion-quality"
"$repro_dir/scan-motion-quality" "$repro_dir/bag-grid.json" \
  "$repro_dir/local8.json" "$repro_dir/metrics.json"
```

The prescribed project build exited 0; search results were 166 checks with
zero errors/failures/skips, and detector results were three checks with one
existing skip. The new protocol retains alpha3/4=0.001 and all seven navigation
parameter restorations, and combines the ray change with a configured 1.25
physics-rate target. Its actual repeated mission/native/recorder checks are
pending here; it cannot isolate ray-policy causality or establish full-route,
E7 geometry or person-accuracy acceptance.
