# Range-20 sensor objective and particle support, 2026-12-02

The unchanged range-20 likelihood-field objective has a substantially better
nearby mode than the stopped AMCL estimate. A later idle diagnostic actually
recorded particles and showed that mode outside their sampled X support.
These are bounded diagnostic findings: the original short mission remains
**failed 0/16**, the later observer aborted **before sending any Spin**, and
no production model change or acceptance pass follows.

Production identity is `6bafff53…`. Actual settings were `likelihood_field`,
range 20 m, 180 beams, sigma-hit 0.2 m, z-hit/z-rand 0.5/0.5, maximum obstacle
distance 2 m, resample interval 1 and both recovery alphas zero. Installed
Nav2 AMCL is `1.3.12-1noble.20260615.153115`.

## Sensor-only results sealed before Native scoring

Three sources were selected solely from actual AMCL/event times: the last
mean before home recording, the exact recovery trigger, and the last actual
mean during stopped recovery. Each grid was centered on its reported AMCL
mean: **±0.75 m XY in 0.025 m steps and ±0.15 rad yaw in 0.01 rad steps**,
115,351 candidates per source. No Native coordinate selected the center,
window, scan, model or parameters. Prior error evidence was already known to
the analyst; this is a separately sealed sensor-only computation, not a claim
of fully blinded experimentation.

The existing scalar likelihood evaluator was extended only to the wider yaw
window and to record both aggregation rules on the same candidates. It used
the installed map distance-field library, exact recorded map/rays and laser
mount. There was no alternative-parameter sweep. All five earlier scalar
references and 34 current scalar/grid checks passed. Results and hashes were
sealed before the independent Native comparison.

| Actual source | LF mean → sampled peak | LF peak/mean | LFP exp(log-peak − log-mean) | LF/LFP peak offset from AMCL, XY/yaw |
|---|---|---:|---:|---|
| Baseline 98.100 s | 16.461830 → 16.889693 | 1.025991 | 2.388665 | LF: (0, −0.100 m, 0); LFP: (−0.050, −0.100 m, −0.010 rad) |
| Trigger 135.702 s | 7.469762 → 22.476234 | 3.008963 | 3.2995e29 | Both: (+0.225, −0.025 m, +0.010 rad) |
| Last mean 144.501 s | 8.857580 → 22.433626 | 2.532704 | 1.1999e27 | Both: (+0.225, −0.050 m, +0.020 rad) |

None of these peaks was on the XY or wider-yaw boundary. The larger yaw
window therefore does not expose a missing large-yaw optimum within these
bounded grids. LF's 99%-of-peak sampled offsets span Y −0.125…+0.150 m at
the trigger and −0.125…+0.500 m at the last mean, while X remains
+0.200…+0.225 m. LFP's sampled 99% regions each contain one grid point;
this discretized sharpness is not a calibrated uncertainty estimate.

The trigger and last-mean reported marginal X standard deviations are
0.014103 and 0.013722 m. Treating the full reported planar covariance as a
Gaussian ellipsoid places the sampled LF peaks at approximately 16.11 and
17.08 Mahalanobis radii; every sampled LF 99% candidate lies beyond 14.26 and
15.01 radii. **That approximation cannot establish actual particle support.**
The original failed-mission bag contains nine topics and no particle cloud.

After sealing, independent Native scoring placed the trigger/tail sensor
peaks 0.070016/0.064511 m from the robot, versus actual AMCL mean errors
0.184573/0.177483 m. The finite sensor objective therefore favors a better
nearby pose, while retaining several centimetres of model/map discrepancy.
It is not proof of a globally correct objective or a successful particle
filter.

## Later idle snapshot: actual missing support

Run `/tmp/cse180-r20-spin-diagnostic-v3-20261202/run-01` aborted its
stationary observer on RGB age 0.501 s. It sent **zero motion goals**.
Recorded exits were raw bag 0, Native 1, camera 1 and driver 1. Before SQLite
access an independent guard verified all recorder PID/start tokens and the
driver dead, with no writable canonical SQLite descriptor. These aborted
collectors remain failed.

The bag contains 178 scans, two AMCL messages and **one particle cloud**,
after one no-motion acknowledgement. The older AMCL message is a retained
144.501 s pose; it was not treated as fresh. The fresh AMCL/scan source is
**1618.800 s**, while cloud node-now header and both message receipt times
are **1618.884 s**. The 84 ms difference is retained: a cloud header is not
a source-image or scan timestamp, and equal receipt time is chronological
association rather than callback-ID proof.

The snapshot contains **501 particles, 128 exact distinct poses**, with a
largest duplicate multiplicity of 15. All weights are exactly 1/501, as
expected after resampling; those weights are not the earlier sensor
likelihoods. Actual X extent is **−0.030205…+0.042583 m**, Y extent
−15.801276…−15.079616 m and yaw extent −1.625419…−1.363941 rad.

The identical sensor-only grid method, centered on the fresh actual AMCL
mean, finds its LF/LFP peak at **(0.250573, −15.519405 m, −1.454170 rad)**.
LF peak/mean is 2.575150 and LFP's relative multiplier is 1.4194e27.
Every sampled LF 99% candidate has X ≥0.225573 m, at least **0.182989 m
beyond all actual cloud X support**. Zero recorded particles reach 99% of
the sampled peak. The best actual particle LF score is 10.026684, versus
sampled peak 22.425338; the nearest actual particle is 0.215086 m from that
peak in XY. These sensor/cloud findings were sealed before Native scoring.

The interrupted Native stream retains 829 complete rows with matching byte
count/hash, no malformed rows or reported fault. A post-seal, exact-source
row places the fresh AMCL mean 0.175308 m from the robot and the sealed peak
0.063106 m away. The nearest actual particle is 0.157178 m from that Native
point. This narrow diagnostic score does not turn Native's exit 1,
`recording_checks_pass=false` or `pass=false` into a qualified capture.

This is direct evidence of missing support **in that later idle snapshot**.
There is no original failed-mission cloud from which to identify exactly
when support narrowed, or to prove that repeated no-motion requests caused
it.

## Why no-motion and scoring sharpness are different mechanisms

Pinned Nav2 source inspection establishes the following behavior:

- A no-motion service sets one Boolean. Several acknowledgements before the
  next eligible scan may coalesce; acknowledgements alone do not count filter
  updates. The next update still uses actual odometry delta.
- With exactly zero delta, the differential motion model adds zero noise.
  Current zero recovery alphas yield no random-map injection; discrete
  resampling copies existing poses. Particle-count bounds affect count and
  duplication, rather than manufacturing missing coordinates. Tiny actual
  odometry differences may add correspondingly tiny noise.
- LF multiplies each particle's prior weight by `1 + sum(pz^3)`; LFP with
  beam skipping disabled uses `exp(sum(log(pz)))`. Both use the same 180
  sampled indices here. LFP can sharply concentrate relative weights, while
  also amplifying correlated or mismodelled beams. It cannot recover a pose
  that has no support merely by reweighting existing coordinates.
- Reported AMCL pose selects the strongest cluster, while its published
  covariance covers the overall filter. Published clouds contain current
  particles after resampling and use node-now headers. These distinctions
  prevent interpreting covariance or uniform cloud weights as a convergence
  or observability guarantee.

The finite objective and snapshot are consistent with a support limitation
that no-motion reweighting cannot repair at zero delta. They do not isolate
premature posterior collapse from insufficient motion-model support over the
preceding route. Nonzero rotation changes both sampled motion noise and
beam-angle alignment; its benefit and costs require the separately recorded
Spin experiment. No model, motion noise, prior, gate or recovery change was
made by this analysis.

## Reproduction and limits

Full source-line citations and hashes are retained in
`/tmp/cse180-r20-particle-support-source-review-20261202/README.md` and
`audit.json`. They refer to pinned Nav2 AMCL 1.3.12 sources:
`amcl_node.cpp` 523–529, 693–720, 788–798, 884–902, 906–981;
`pf.c` 153, 270–280, 326–412;
`differential_motion_model.cpp` 48–110;
`lf.cpp` 60–127 and `lfprob.cpp` 68–190.

The [data packet](data/amcl-range20-particle-support-20261202.json) includes
both sensor-stage seals, numerical summaries, separate Native postscores,
source review, closure exceptions and artifact hashes. Generated grids and
raw recordings remain outside Git. Principal offline commands were:

```bash
python3 /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/prepare.py
ruby /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/decode-selected.rb
# Isolated /tmp build only; links installed map library, initializes no ROS node.
g++ -O3 -std=c++17 -I/opt/ros/jazzy/include \
  /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/objective.cpp \
  -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib -lmap_lib \
  -o /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/objective
python3 /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/verify_and_seal.py
python3 /tmp/cse180-amcl-r20-wide-yaw-objective-20261202/native_postscore.py
ruby /tmp/cse180-r20-spin-v3-closed-cloud-analysis-20261202/closed-guard.rb
ruby /tmp/cse180-r20-spin-v3-closed-cloud-analysis-20261202/decode_sensor_only.rb
python3 /tmp/cse180-r20-spin-v3-closed-cloud-analysis-20261202/prepare_objective.py
python3 /tmp/cse180-r20-spin-v3-closed-cloud-analysis-20261202/score_cloud_and_seal.py
python3 /tmp/cse180-r20-spin-v3-closed-cloud-analysis-20261202/native_postscore.py
```

Each objective invocation and output is pinned in the retained packets;
`objective INPUT OUTPUT 20` computes the fixed range-20 model on a prepared
input. Native scripts must run only after their sensor-stage seals exist.
No live LFP trial, completed two-Spin run, repeat qualification, full mission
or complete coverage is claimed here.
