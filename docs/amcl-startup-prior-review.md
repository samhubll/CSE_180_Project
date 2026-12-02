# AMCL startup prior: source and failed-trial audit

The configured-pose startup path in installed Nav2 AMCL 1.3.12 initializes a
point mass. This is a concrete initialization problem; it is not proof that
initialization alone caused every later localization failure. The proposed
startup correction has compiled and passed ten focused pure C++ checks. Its
fresh-world launch, particle spread and mission accuracy remain **UNRUN** in
this evidence packet. No acceptance gate is marked passed here.

## Source mechanism

The [versioned AMCL node](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/amcl_node.cpp)
first prepares the normal prior in `initOdometry`: XY standard deviation
0.5 m and yaw standard deviation 15 degrees. However, `set_initial_pose=true`
makes `on_activate` create a new pose message and fill its pose fields only.
Its covariance stays zero. `handleInitialPose` copies that covariance into
`pf_init`, replacing the normal spread. This version does not declare or read
`initial_cov_*` parameters; adding those names to YAML would not fix this path.

The [particle-filter implementation](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/pf/pf.c)
draws initial particles from that Gaussian. Resampling copies existing poses;
it does not add Gaussian jitter. With the actual recovery alphas both zero,
the slow/fast likelihood averages remain equal and random-pose injection has
zero probability. A no-motion update with zero odometric delta cannot create
missing hypotheses through the
[motion model](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/motion_model/differential_motion_model.cpp).
It can reweight and further resample existing support.

The actual settings are 500–2000 particles, resampling every update and
0.05 m/rad motion update thresholds. `pf_err=0.05` is a histogram error
parameter, not a five-centimeter position guarantee. The implementation uses
0.5 m XY and 10-degree yaw histogram bins. More identical particles do not
broaden a point mass.

An isolated C++ check against the actual installed `libpf_lib.so` exercised
2,000 zero-covariance particles through 20 synthetic no-motion, equal-score
reweight/resample cycles. Every pose stayed identical and no random callback
occurred, despite declining synthetic likelihood. The normal prior produced
sample XY standard deviations 0.4915/0.4970 m. A separate nonzero-recovery
synthetic control exercised the injection callback. This is an offline
mechanism check, not a recommended recovery profile or live reliability test.

## Closed 12 m failure

The [failed R12 trial](amcl-twelve-meter-live-validation.md) remains failed
0/16. Its first retained AMCL source at 0.102 simulated seconds reports only
covariance roundoff near zero. It predates native capture and cannot be
source-paired to native truth. At the first available paired source,
46.002 s, the mean is approximately 0.0000196 m from native position and its
covariance remains effectively a point mass.

The independent audit pairs 146 of 147 AMCL means with actual native root
brackets at most 50 ms away, with interpolation and no extrapolation. At
135.000 s, XY error is **0.299168 m**, while the reported principal XY standard
deviations are **0.011181/0.025785 m**. The error divided by the reported
standard deviation along its direction is 14.836. Fifteen means exceed
0.25 m; their maximum-principal standard deviation has median 0.034587 m.
These ratios diagnose overconfident reported covariance; they are not Gaussian
confidence statements. No particle cloud was recorded, so exclusion of the
correct hypothesis from the actual late cloud remains **UNVERIFIED**.

The recorded map is 1006×1674, 0.03 m resolution, origin (-15.1,-25), with
identity rotation. AMCL's ignored map-origin rotation therefore does not affect
this map. The direct half-cell coordinate convention is about 0.0212 m in XY,
not a 0.3 m translation. This does not exclude scan aliasing. The recorded
camera optical rotation maps Z forward, X right and Y down conventionally;
camera TF does not enter the independent AMCL-mean/native-base comparison.

## Focused correction and next observation

The new C++ `localization_initializer` runs only at warehouse startup. With
AMCL's automatic pose disabled, it reads the configured initial mean through
AMCL's parameter service. It waits for an active lifecycle state, progressing
simulated clock and the actual AMCL initial-pose subscriber, then publishes
once with the upstream normal covariance. It refuses an observed preexisting
AMCL pose. Completion requires a finite, unit-quaternion, nonzero-covariance
AMCL response whose source is between publication and the current clock.
One bounded candidate allows clock callback ordering without accepting future
data. The launch has a 180-second wall budget, with individual outstanding
service waits bounded to 250 ms; normal exit does not shut down the world.
No truth input, runtime reset, mission tolerance or
perception behavior was added.

The next fresh launch must record the actual `/initialpose`, `/amcl_pose` and
`/particle_cloud`, then verify spread, source-time scan consistency and
independent native accuracy before claiming adoption. Particle-cloud headers
use AMCL publication time, whereas AMCL pose headers use scan source time;
they must not be silently treated as identical timestamps. Wider initial
support can still converge to an alias or lose hypotheses later. Hold other
settings fixed while testing this correction.

The [evidence JSON](data/amcl-startup-prior-review-20261202.json) pins the
upstream inputs, installed library, closed raw recording, native rows,
covariance calculations and isolated initializer build/tests. Reproduction
helpers are under `/tmp/cse180-amcl-particle-support-review-20261202/`.
Copy the helper and change its output `base` to a new directory before
repeating `python3 covariance-audit.py`; retain the pinned read-only inputs.
The installed-library experiment compiles with `g++ -std=c++17 -O2
-I/opt/ros/jazzy/include pf-initialization-check.cpp -L/opt/ros/jazzy/lib
-Wl,-rpath,/opt/ros/jazzy/lib -lpf_lib -o NEW_OUTPUT_BINARY` and runs without
ROS initialization. The initializer check directory is
`/tmp/cse180-localization-initializer-check-20261202/`. Neither check launched
ROS nodes or changed the original workspace build.
