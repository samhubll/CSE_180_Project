# AMCL motion-noise evidence and prospective trial

The proposed one-field change, `alpha4: 0.2` to `0.001`, is **UNRUN** in
this evidence. It is a calibration candidate for the simulated robot, not a
measured optimum or a navigation PASS. No configuration or production code
was changed while preparing this packet. The active lifecycle/clock-fault
test must finish before a fresh world and new candidate identity are used.

The [evidence JSON](data/amcl-motion-noise-validation-20261202.json) retains
all 13 observed spin intervals, exact measurements, raw-input hashes and the
offline helper. Known person positions play no part in this analysis.

## Exact model and proposed change

Installed `ros-jazzy-nav2-amcl` reports
`1.3.12-1noble.20260615.153115`. The
[upstream 1.3.12 DifferentialMotionModel source](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/motion_model/differential_motion_model.cpp)
implements translational sampling variance as
`alpha3*d*d + alpha4*r1*r1 + alpha4*r2*r2` (lines 85–90), where the two
rotation-noise magnitudes treat forward/backward travel symmetrically. It
sets the first rotation to zero for translation below 0.01 m (lines 51–66).
Thus a small pure-spin update gives translation standard deviation
`sqrt(alpha4)*abs(delta_yaw)`, applied along each particle's heading. The
downloaded versioned source is hashed separately from the installed package;
no binary/source equivalence or disassembly check is claimed.

For a **0.05-rad update**, matching the recorded `update_min_a` threshold:

| alpha4 | Translation sampling standard deviation |
|---|---:|
| Current 0.2 | 0.022360679775 m (22.36 mm) |
| Proposed 0.001 | 0.001581138830 m (1.58 mm) |

The candidate has 200 times less variance and about 14.14 times less
standard deviation. This is **particle proposal noise**, not a prediction of
MAP-frame position error. Actual update angles may exceed the threshold;
the noise scales with the actual rotation. Laser weighting and resampling
also affect the resulting estimate.

## Actual spin observations

The finalized run
`/tmp/cse180-validation/20261202-lifecycle-scope-live01` used production
identity `3bbdc8bb7c7bcefd1708e40f57619d2bc410dfdedf92ccc5532c93f75fe87769`,
all alphas 0.2, the differential model, AMCL range 8 m and simulated time.
It **failed** `achieved_pose_gate_failed` with 11/16 qualified views after
329.355088637 wall seconds. It is not relabeled as passing.

An offline reader selected every completed spin action's source-time
envelope from the saved mission events. It read native Gazebo robot poses
and saved `/odom` CDR samples inside each envelope, without interpolation.
First/last source times and sample counts are retained for both streams;
the endpoints are independently sampled, not exact simultaneous pairs.

Across the **13 dependent spin episodes**, native net XY displacement was
**0.068636–0.379619 mm**, and maximum displacement from a spin's first
native sample was at most **0.379619 mm**. Odometric net displacement was
at most **7.181e-12 m**. These observed physical motions are much smaller
than the current pure-rotation translation proposal scale. Do not describe
every spin as moving less than 0.2 mm.

| Spin source-time envelope (s) | Native net XY (mm) | Next strict map gate |
|---|---:|---|
| 364.929–370.536 | 0.202872 | At 371.523 s: XY 0.111119590 m; yaw 0.138683708 rad |
| 451.482–459.930 | 0.379619 | At 460.920 s: XY 0.149256500 m; yaw 0.077763392 rad |

Both yaw errors were within 10 degrees; both XY errors exceeded the
unchanged 0.05 m tight-stop limit. The table compares physical motion with
the subsequent map-to-target gate, **not** a simultaneous estimate of
map/native error or proof that alpha4 caused the gate failure.

The full-native refinement supplies a crucial counterexample to treating
all map motion as unwanted diffusion. At event time 451.482 s before the
last spin, map/native XY error was **0.180508442 m**, while physical
distance to the target was **0.197508883 m** and Search's map-to-target gate
reported only **0.019325776 m**. At the failed gate at 460.920 s, physical
target distance remained **0.197095745 m**, but map/native error improved
to **0.063601156 m**. The estimate moved toward the physical pose. These
are event-time interpolated diagnostics: the events do not record the
control pose's own source stamp. They do not replace exact image-time
measurements. The [failed-run record](lifecycle-scope-live-validation.md)
pins the refinement and its timing limit.

Lowering alpha4 must not suppress this useful correction or merely keep
an inaccurate estimate inside the XY gate. Success requires actual
source/native comparison during the candidate's transits and views;
an apparently steadier map pose alone is insufficient.

## Limits and required prospective validation

The episodes share a world, controller, starting state and localization
history. They are not independent statistical trials and do not fit an
alpha4 variance or establish a statistical lower bound. The 0.001 choice
retains nonzero noise and is deliberately more conservative than directly
treating these small displacements as a calibrated distribution. Other
causes of map motion are not excluded.

Lower alpha4 also reduces translation uncertainty during curved travel
through both rotation terms. It can underrepresent slip or make correction
of existing position error harder. Preserve alpha1/2/3/5, motion model,
range, laser weights, update thresholds and all mission/perception gates.
In particular, reducing alpha4 does not calibrate the observed rotational
odometry error or justify reducing the other noise terms.

After the current F5 case ends, predeclare a fresh-world one-field trial
and record its actual effective parameters and new source identity. Require
repeated two-stop 16-view/home runs, including the tight stop and real
curved transits, with saved source-time/native pose comparisons, scan health,
source safety, stop and cleanup evidence. Predeclare the repetition count
before execution. Keep the tight 0.05 m /10-degree view gate, home
0.25 m /0.1-rad gate, source-time TF, 20-ms depth matching and all other
acceptance criteria. A single passing smoke run does not establish
repeatable navigation, full warehouse coverage or person accuracy.
