# Bounded rotation diagnostic: health improves, stronger mode remains unsupported

The closed **V5** Gazebo diagnostic completed both fixed MRTP Spins and all
stationary gates. R8 scan/map median residual improved **0.21→0.18 m**, while
the actual particle cloud still omitted a substantially higher-scoring sensor
mode. This is a standalone diagnostic, not mission, person-localization,
return-home or complete-coverage acceptance. The earlier R20 mission remains
**failed, 0/16 views**, with no verified home return.

The [concise measurements and hashes](data/amcl-rotation-diagnostic-20261202.json)
refer to `/tmp/cse180-r20-spin-diagnostic-v5-20261202/run-01`, source/configuration
`6bafff53f278b0b4c5132988ef2f34fc0e0870881da8cfef2bd13b923804ea76`.
Production settings were unchanged: AMCL `likelihood_field`, range20 m,
alpha3=.02/alpha4=.001, resample interval1 and recovery alphas0. Person detector
and RGB-D usable ranges were unchanged; the scan-health domain remained8 m.

## Procedure and actual closure

The sole simulator owner held the existing mission lock and verified process
PID/start tokens. The C++ MRTP worker received only **+π/2 then −π/2**, with
60 wall seconds per action and existing Nav2 Spin collision simulation.
No translation goal, initial pose, map offset, person truth or Native-derived
motion target was supplied. Every project/helper node used simulated time.

The stationary C++ gate **observed sensors and requested legitimate AMCL
no-motion updates**; those requests change filter update state. It published
no pose/velocity and sent no motion goal. Before each pair of updates it
proved ≥3 simulated seconds of actual odometry at ≤.01 m/s and ≤.02 rad/s,
with gaps≤.3 s. Each Spin was followed by two update requests and a further≥10 s
stopped tail. Sensor age limits remained.5 s, local costmap1 s. RGB, depth
and CameraInfo observers matched the actual reliable/volatile image transport.
An acknowledgement alone never established physical stopping or accuracy.

RAW9 plus `/particle_cloud`, NativeV2 and CameraV5 were armed before motion.
Native and camera had fixed180 wall-second captures. Driver, both workers
and all three captures exited0; Native metadata reports complete, uninterrupted
recording and its raw output hash was verified. All capture PIDs were absent
and no writable bag descriptors remained before read-only SQLite analysis.

| Action | Worker wall / simulated s | Raw UUID state | Final continuous stopped s |
| --- | --- | --- | --- |
| +π/2 | 7.702209 /3.372 | EXECUTING→SUCCEEDED | 18.792 |
| −π/2 | 7.108906 /3.423 | EXECUTING→SUCCEEDED | 17.280 |

The two UUIDs were distinct. Success preceded **9/8 nonzero odometry samples**;
stopping was subsequently proved from odometry. Both final tail gates covered
10.008 simulated seconds, with no invalid odometry or gaps>.3 s. All202 recorded
`/cmd_vel` samples had exactly zero linear components; maximum angular command
was.6 rad/s. Zero commanded translation does not imply exactly zero displacement.

## Sensor-only results, then held-out Native scoring

For each phase, the R8 replay used every scan in its final2 simulated seconds:
20 scans, recorded scan-time TF, the fixed laser mount and
the production C++ distance field. No latest transform or Native pose selected
these scans. Cloud snapshots below are the last actual update within the phase;
they were **not retimed to the tail end**. Their scan sources were2001.300,
2014.401 and2040.801 simulated seconds.

| Phase | R8 median /P90 m | Support | Unique poses /501 | Selected AMCL Native xy error m |
| --- | --- | --- | --- | --- |
| Baseline | .21 /.30 | 108 | 81 | .168952 |
| After +π/2 | .18 /.30 | 107 | 305 | .157268 |
| Returned angle | .18 /.24 | 107 | 271 | .139470 |

Each R8 row was constant across its20 scans. These are two associated cohorts:
tail-window health metrics and three separately selected AMCL/cloud updates.
Their actual yaw errors were−.017190,−.019737 and−.007595 rad. Three updates do
not establish a mission-wide pose-error bound or person-localization accuracy.

The separate sensor-only objective evaluated the actual R20 model on a grid
centered on each actual AMCL mean: XY±.75 m/step.025 m, yaw±.15 rad/step.01 rad,
115,351 candidates per scan. LF uses `1+sum(pz^3)`; the comparison LFP uses
`exp(sum(log(pz)))` without beam skipping. Both examined the same source rays
and components. Twelve independent scalar checks passed. LFP was an offline
comparison; the live model remained LF.

All three actual clouds had501 particles and uniform weights1/501, consistent
with publication after resampling. Their maximum X values were.042583,.072295
and.087776 m. The nearest actual particle remained.190222,.171141 and.152559 m
from the respective sampled LF peak. **Zero particles** reached99% of that
sampled peak, and zero lay within.1 m/.05 rad of it. Those occupancy rules are
retrospective sensor-only diagnostics, not predeclared V5 acceptance criteria.
Resampling multiplicity describes support; uniform weights are not raw beam
likelihoods. Small covariance alone does not establish adequate support.

Sensor choices, grids and summaries were sealed before Native scoring. The
sampled LF peaks' held-out xy errors were.048097,.059433 and.046220 m; these
are objective candidates, **not corrected live PF estimates**. No grid pose was
sent to TF or the robot. Cloud headers use node time; AMCL uses scan time.
Their association follows recorded chronology/receipt, not identical headers
or proof of an identical callback invocation.

## Preserved failed preparation attempts and reproduction

V1 stopped before motion on embedded Ruby syntax; its bag exit143 remains a
failed prearm receipt. V2 lacked hidden-topic recording and failed RAW9 arming
(bag0). V3 failed before Spin on RGB age.501 s after one no-motion ACK; V4 did
the same on depth age.501 s after two ACKs. Both interrupted Native/camera
captures exited1, bag0. Every driver exited1; no Spin worker started in V1–V4.
Their directories remain alongside V5. Transport corrections preserved all
freshness limits; these failures were not relabelled as successful tests.

Offline source replay: `/tmp/cse180-r20-spin-analysis-20261202/source-only.rb`
accepts a closed run and a **new** output directory; `source-metrics` consumes
its `bag-grid.json`/`source-hits.json`. Camera and action audits are adjacent.
Objective/Native reproduction and hashes are frozen under
`/tmp/cse180-r20-spin-v5-closed-cloud-objective-20261202`. The JSON pins both
pre-Native seals and the final review manifest. All320 saved PPMs passed exact
source/array headers, layout, byte length and SHA256 checks; all were empty,
with zero boxes or reported capture drops, so no positive recognition was demonstrated.
