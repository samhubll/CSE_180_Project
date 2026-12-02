# The candidate55 error persists in the direct AMCL posterior

The failed short qualification's approximately0.55m final error is not explained
by TF's1s dating convention or incremental odometry drift alone. Direct AMCL means
remain wrong when compared with native poses **at the exact same AMCL source
headers**. This is a closed-data causal breakdown, not a fix, parameter fit or
acceptance PASS. The original [failed qualification](navigation-retry-short-failure-20261202.md)
and its partial camera recording remain unchanged.

[The score record](data/navigation-retry-localization-cause-20261202.json) retains
source brackets, signed XY errors, the fixed reference and20 pinned artifacts.
All calculations use the source55 trial01 recording after writer/PID closure.
No pose, fitted value or frame alignment was published or supplied to ROS.

## Separate the three quantities

| Same-source comparison | Samples | Median XY error | Maximum XY error |
| --- | ---: | ---: | ---: |
| Direct AMCL mean versus native, at actual AMCL header |1,007 |0.427288m |0.611322m |
| Source-time map TF plus odometry versus native, at those same headers |1,007 |0.426778m |0.611488m |
| Difference between those two map estimates |1,007 |0.004157m |0.166992m |
| Incremental odometry versus native, fixed-start score alignment |15,064 |0.138067m |0.175756m |

The TF-versus-direct-AMCL difference has P950.050043m and increases during some
transients. Its median and persistent late values are much smaller than the
approximately0.55m map error. Direct AMCL itself has late median0.533631m error;
retagging TF or using latest TF would not make that posterior correct.

AMCL's actual transform_tolerance is1.0s. For **all1,007 actual AMCL headers**, the
recorded map/odom edge stamped at header+1s, composed with odometry at the
underlying measurement header, reproduces the direct AMCL mean to within
**1.59e-14m**. This verifies the dating/frame-chain relation in the real data.
It is a diagnostic identity only; no transform was backdated, replaced or used
as a production image-time fallback.

For odometry scoring, one rigid XY/yaw frame alignment is fixed at the actual
recorded-home source87.408s. It merely expresses odometry and native in common
validation coordinates. It is not optimized over the trajectory, not a sensor
calibration, and **must not enter ROS or parameter fitting**. All15,064 actual
odometry source stamps pair with native brackets<=50ms, with no missing scores
and maximum36ms odometry gaps. Maximum yaw drift is0.090375rad. Sampled native
and odometry path lengths are22.664852m and22.732578m respectively; neither is
converted into a wheel/model setting. Nonzero slip or motion-model error is not
ruled out, but its measured position drift is smaller than the map error.

![Closed independent source-pose scores](assets/navigation-retry-localization-cause-20261202.png)

## Signed errors identify the additional map correction

At the recorded home source, map minus native is
**(+0.077434,+0.156561)m**. The preceding real AMCL observation has header86.202s,
1.206s before that reference, and the same mean at the stopped robot; it is
scored at its own header, not interpolated or relabeled as a home-time message.

At terminal source629.967s:

- Map minus native is**(+0.006941,+0.552932)m**.
- Fixed-reference odometry minus native is**(−0.070225,−0.103529)m**.
- The additional map correction relative to that scored odometry frame,
  beyond the initial map offset, is**(−0.000268,+0.499900)m**.

The vector decomposition is checked explicitly:

`final map error = initial map offset + incremental odometry error + added map correction`.

Thus the growing positiveY map bias is present in the map-localization posterior;
it is not simply the independently measured odometryY drift, which has the
opposite sign at terminal. This does not identify whether the remaining cause
is map/sensor model, likelihood, posterior initialization, environment mismatch
or filter tuning. Those alternatives still require legitimate sensor/map work.

The existing readiness metric favors the estimated pose's smaller median in
101/110 sampled scans, although physical localization is wrong. That metric
scores endpoints on known map cells; physical and estimated support subsets can
differ. It is not the actual AMCL likelihood or a full observability calculation,
and a small residual must not be presented as proof of pose accuracy.

The analyses exited0 and preserve all adverse values. Reproduce the scores with:

```bash
python3 /tmp/cse180-navigation-retry-causal-20261202/score_only.py
python3 /tmp/cse180-navigation-retry-causal-20261202/score_all_odometry.py
```

The raw source/TF/native records are immutable inputs. Every query uses actual
source brackets without extrapolation. Native data remains validation only;
source-time perception and all scoring/qualification limits stay unchanged.
A fresh qualified run, E7 views, full missions and final acceptance remain pending.
