# Independent odometry and map-pose diagnostics

The baseline exceeds the predeclared diagnostic limits. This is a matched
trajectory measurement, **not a mission PASS, a person-localization accuracy
result or a fitted odometry noise model**. No simulator, odometry, AMCL alpha,
likelihood or acceptance parameters changed in this analysis unit.

The declaration at `2026-12-01T23:10:46Z` fixed minimum odometry travel **3 m**
and cumulative turn **π**, odometry P95 horizontal/yaw limits **0.10 m /
0.05 rad**, and map-pose P95 limits **0.25 m /0.05 rad**. The
[compact measured record](data/odometry-baseline-01.json) includes that original
manifest, source identities, input hashes, sample counts and phase groups.

## Measurement method and scope

The C++ [offline analyzer](validation-tools/odometry_analysis.cpp) reads
finalized collector JSON and native Gazebo JSONL. It selects the model named
**exactly `turtlebot4`**, never a similarly named visual model or the first
`base_link`. Native `header.stamp.sec` strings and integer nanoseconds are
parsed as integer source times. Nonfinite/invalid samples and conflicting
duplicate stamps cannot earn matches.

At each native timestamp, valid odometry is interpolated only when both
brackets lie within **0.05 simulated seconds**; an exact valid sample needs no
interpolation. XY is linear and yaw follows the shortest wrapped arc. There
is no extrapolation. One SE(2) transform aligns the **earliest matched pose**;
the transform stays fixed for every later odometry error. Later drift is not
removed by refitting, scaling or truth-seeded production localization. The
older `native-before.raw` snapshot is at a different time and is not used as
the alignment anchor.

Map-to-base poses from distinct `source-poses.processed_records` are compared
**directly** to source-time-interpolated native world poses, under the course
map=world assignment. No alignment is applied to this map-pose comparison.
This measures the source-time map/TF estimate, rather than a raw AMCL callback
at an unrelated time. Probe motion/stationary labels use nearby odometry;
they are detector-sampled speed phases, not mission-state labels.

P95 uses nearest rank `ceil(0.95*n)`; even-count medians average their middle
pair. Yaw errors are absolute wrapped differences. Trajectory lengths and
cumulative absolute turns omit intervals longer than 0.10 s, and count those
gaps explicitly. The minimum-motion check uses the **matched odometry cohort**
so unmatched late motion cannot qualify earlier error measurements.

## Observed baseline 01

Raw capture directory:
`/tmp/cse180-validation/20261201-odometry-01/baseline-01/`.

| Quantity | Median | P95 | Maximum | RMSE |
| --- | ---: | ---: | ---: | ---: |
| Initially aligned odometry horizontal error | 0.141369 m | **0.814780 m** | 0.814893 m | 0.322208 m |
| Initially aligned odometry yaw error | 0.051321 rad | **0.192125 rad** | 0.197027 rad | 0.112811 rad |
| Direct source-time map/world horizontal error | 0.214914 m | **0.303249 m** | 0.354799 m | 0.223944 m |
| Direct source-time map/world yaw error | 0.010411 rad | **0.037100 rad** | 0.051847 rad | 0.017373 rad |

Of 10,000 native samples, **9,971** match odometry and **29** fail the tight
bracket requirement. The matched trajectory has **7.429319 m** odometry travel
and **12.105423 rad** cumulative turn, satisfying the declared excitation
minimums. All **240 distinct processed images** match native truth; 67 carry
the probe's motion label and 173 its stationary label. Odometry horizontal
and yaw P95 and map-pose horizontal P95 fail their limits. Map-pose yaw P95
passes its limit; this does not mean every yaw error is below 0.05 rad.

The native recorder reached its **10,000-message cap**, covering only
**156.426 simulated seconds**. The 7,178-sample odometry collector covers
**258.732 simulated seconds /300 wall seconds**. Those durations are not
interchangeable. All processed-image matches lie inside the native interval,
but no truth comparison is claimed for the uncovered odometry tail.

The source collector completed, but its **overall, A4 and B3 flags are false**;
the odometry collector's recording-only pass is true. The analyzer preserves
those failures. Its `matched_diagnostic_inputs_qualified` field describes
arithmetic/input qualification of the matched cohort, not complete-duration
capture, source-contract or mission acceptance. The retained raw contract
failures need their own investigation; these measurements cannot repair them.

The measured drift does **not** justify reducing AMCL motion-noise alpha
parameters. One trajectory does not separate systematic geometry/integration
error, slip, stochastic noise and map/localizer effects. Denser laser or other
engineering trials require separately declared settings and fresh evidence;
a changed initial state is not a controlled repeat of this baseline.

## Declared laser-update comparison: not selected for production

The temporary AMCL candidate changes only `max_beams:60→180`,
`update_min_d:0.25→0.05` m and `update_min_a:0.20→0.05` rad. All five
motion-model alphas remain 0.2; likelihood settings and strict mission gates
stay unchanged. The generated parameter file is passed explicitly to the
normal course launch. Neither this candidate nor its measurements justify
reducing the motion-noise alphas.

The first attempt applied those three keys to an already drifted state.
It failed readiness with `scan_map_localization_consistency` after
**92.052615 wall seconds**, **0/8 views**, and no action starts. It cannot
measure moving performance. The
[retained failed result](data/laser-profile-drifted-start-failure-20261201.json)
must not be interpreted as an initialized comparison.

The fresh comparison used the normal configured course spawn/AMCL initial
pose, without a truth initializer. It failed **9/16 views** after
**408.360249 wall /202.317 simulated seconds**, with
`action_navigate_aborted`. There were **zero localization recoveries**;
the last strict scan residuals were median **0.0 m**, P90 **0.060 m**,
121 known hits. Its first tight transit took **151.539558 wall seconds**.
After the next spin, a stopped pose was **0.216250 m** from the 0.05 m-gate
target while yaw error was **0.080492 rad**. Corrective navigation aborted.
The actual course log also contains `Failed to make progress` events.
The result reports stopped motion and all cleanup flags true; home was
unreached and its negative error sentinels are not measurements.

The [independent matched comparison](data/odometry-laser-fresh-02.json)
uses the same predeclared diagnostic limits as baseline01. It matches
**19,781/19,796 native samples** to odometry; six fail the tight bracket
requirement and nine lack an upper bracket. The matched path is
**9.586277 m**, with **14.452457 rad** cumulative odometry turn.

| Quantity | Median | P95 | Maximum |
| --- | ---: | ---: | ---: |
| Initially aligned odometry xy | 0.694269 m | **0.719553 m** | 0.722252 m |
| Initially aligned odometry yaw | 0.224947 rad | **0.361900 rad** | 0.367402 rad |
| Direct source-time map/world xy | 0.190498 m | **0.526020 m** | 0.530521 m |
| Direct source-time map/world yaw | 0.002784 rad | **0.029124 rad** | 0.069637 rad |

All **396 distinct processed images** match native truth (89 motion,
307 stationary). The source-contract collector passes A4/B3 with zero
rejections; all arrays are empty. Its actual rate is **1.994949 simulated
Hz** and arrival-age median/P95/maximum is **0.294/0.369/1.146 simulated
seconds**. The native interval is 216.132 simulated seconds; the 420-wall-
second odometry capture spans 216.468 simulated seconds. Their small
unmatched boundaries remain explicit.

The candidate fails the predeclared odometry xy/yaw and map xy P95 limits.
Good scan agreement did not establish accurate map position. This fresh
initial state and longer action stalls differ from baseline01, so these
numbers do not establish a controlled improvement or degradation due only
to laser settings. The candidate remains experimental, not a final setting
or a full-mission/person-localization PASS.

Reproduce from the retained raw captures with the standalone analyzer command below,
substituting
`/tmp/cse180-validation/20261201-odometry-01/candidate-fresh-02` and its
`manifest.json`. The declaration predates motion, at
`2026-12-01T23:33:03Z`; compact output retains input and analyzer hashes.
Raw mission, action and event evidence is linked from the
[failed fresh-start record](data/laser-profile-fresh-start-failure-20261201.json).

## Observed physical camera domain

Native model quaternions give body-root z **[-0.00453848,-0.00438425] m** and
up-vector tilt **[0.219583,1.396652]°**. Composing the declared fixed mount
`(-0.0596,0,0.24353)` gives physical camera height
**[0.23756680,0.23891555] m**. These are observed native-subset extrema under
that rigid-mount assumption. They fit the earlier conditional z=0.20–0.30 m,
tilt≤2° domain for this subset, while showing a difference from the structurally
planar **virtual** TF camera. They do not bound every future pose, establish
visual/depth registration or issue E7 PASS.

## Reproduce without ROS or simulator access

The source has a JSON-only CMake target, with no ROS target dependencies:

```bash
cmake --build /tmp/cse180-validation-tools --target odometry_analysis -j1
/tmp/cse180-validation-tools/odometry_analysis --self-test
```

That existing collector build directory must first be configured as described
in its [README](validation-tools/README.md). A fully standalone build needs
only C++17 and the installed nlohmann JSON header. This Ruby invocation passes
compiler arguments directly and embeds the actual source hash:

```bash
ruby -rdigest -e 'source="docs/validation-tools/odometry_analysis.cpp"; sha=Digest::SHA256.file(source).hexdigest; args=["g++","-std=c++17","-O2","-Wall","-Wextra","-Wpedantic","-DODOMETRY_ANALYSIS_SOURCE_SHA=\"#{sha}\"",source,"-o","/tmp/odometry_analysis"]; exit(system("nice","-n","10",*args) ? 0 : 1)'
odom_run=/tmp/cse180-validation/20261201-odometry-01/baseline-01
/tmp/odometry_analysis --self-test > "$odom_run/analysis-self-test.json"
/tmp/odometry_analysis "$odom_run/manifest.json" "$odom_run/odometry.json" \
  "$odom_run/native-poses.jsonl" "$odom_run/source-poses.json" \
  "$odom_run/analysis.json" "$odom_run/mission.json.events.jsonl"
ruby docs/validation-tools/summarize-odometry-analysis.rb "$odom_run/analysis.json" \
  "$odom_run/analysis-self-test.json" /tmp/odometry-baseline-01.json
```

The analyzer writes JSON plus `.odom.csv` and `.amcl.csv` matched-sample traces.
It exits zero when analysis completes even if the numerical diagnostic fails;
parse `diagnostic_status` and the preserved collector flags. Optional action
windows close on either `action_result` or `action_interrupted`. They include
worker discovery time, do not establish actual stopped boundaries, and cannot
support a fitted wheel-calibration ratio. No such ratio is fitted here.

All **18** math checks pass, covering initial alignment, drift without refit,
angle wrap, missing/too-wide brackets, exact-name selection, invalid inputs,
physical tilt and disconnected-path handling. An initial synthetic path
fixture mistakenly specified an absolute end yaw; it was corrected to the
declared relative turn and the tests rerun. That initial failure is retained
in the compact record, not counted as a pass.
