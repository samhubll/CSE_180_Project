# Startup prior observed; independent accuracy guard failed

Source `4454b35befc825d1be1424457f1f6999850f2711ffadc9dd8437daedd31296a3`
completed its actual two-stop **16/16-view and home** smoke run, but failed
the predeclared independent native accuracy guard. It is **not qualified**
for a second repetition or full-route adoption. The
[evidence JSON](data/amcl-startup-prior-live-validation-20261202.json) retains
both outcomes and the finalized raw/helper hashes.

The prescribed build passed; search reported 200 tests with no errors,
failures or skips. Detector reported three tests with one existing skip and
no errors or failures. The fresh warehouse command used `headless:=True`.
The protocol retained normal physics and the previous AMCL/motion/perception
settings apart from startup initialization. Removing the GUI changes workload,
so this is not an isolated causal comparison with the preceding R12 trial.

## Actual initialization evidence

The independent startup probe received exactly one `/initialpose` at
**0.009 s**, with the actual configured mean `(2.12,-21.3,1.57)` and covariance
0.25/0.25/0.06853891945200942. No truth supplied that mean. The first recorded
AMCL response has laser source **0.102 s** and positive variances
0.150422297/0.235689348/0.048387335. The initializer then exited normally;
a sealed 234-line launch prefix preserves publication, response and clean exit.

The first recorded particle cloud contains **1,799 particles** with positive
spread. Its header is **0.618 s**, AMCL publication time, rather than the
0.102 s laser source. The independent probe's 431 AMCL and 430 cloud events
were all corroborated against raw CDR. The 300.0086-wall-second startup
recording contains 433 AMCL and 432 cloud messages including its final tail.

The raw bag contains **zero `/initialpose` messages**: its subscription was
created about 159 ms after publication. The independent probe retained the
single message's mean, frame, source stamp and all 36 covariance values;
it did not retain its Z position or complete quaternion. The first strict
raw-initialpose audit failed and remains saved. The subsequent audit explicitly
uses the independent probe for that publication and raw CDR for AMCL/clouds.
It does not relabel the missing raw message.

## Motion, accuracy and return

The mission completed in **501.756 wall /470.133 simulated seconds**, with
zero localization recoveries. Its reported map return errors were
**0.046583 m /0.050181 rad**, with stopped motion and all cleanup flags true.
All **192** logged local/full scan-metric containers replay exactly at 96
distinct sources. The local support was 73–263; none of these selected local
sources failed the existing diagnostic. Four full-range diagnostics failed
while their local diagnostics passed; full range was not used for readiness.

The independent guard fails across **57 credited image sources**: XY error
median **0.295112 m**, maximum **0.309284 m**, exceeding the declared 0.25 m
limit. Maximum yaw error is 0.014005 rad. The separate quick guard and the
full source-time audit agree. No second repetition was executed.

The recorded home was already **0.174663 m** from native position before the
first movement. Five native-paired pre-motion AMCL means progress from
0.049340 m error at 32.100 s to 0.174663 m at 73.902 s while native position
stays unchanged. Thus travel odometry drift alone cannot explain this initial
bias. The initializer fixes the observed point-mass startup path; it does not
resolve the sensor/map estimate's accuracy.

Across 1,013 native-paired AMCL means, maximum XY error is **0.356783 m**.
At terminal source **545.079 s**, recorded TF/native error is
**0.310181 m /0.036548 rad**. Native position was **0.141084 m** and yaw
0.017908 rad from its actual starting pose. This physical return observation
does not cure the global localization error. The first decoder window lacked
the terminal TF bracket; a new bounded query of the closed bag supplied it.
Both audit versions remain saved, and no transform or native extrapolation
was used.

Native v2 recorded 29,682 exact-root samples, maximum gap 24 ms, covering the
mission. Camera v4 saved and independently verified **979 empty-array PPMs**,
with 15 declared warmup callbacks and no recording drops. These empty frames
prove neither person absence nor recognition. The initial source-safety cohort
accepted 317 images, excluded 17 warmup arrays and safely rejected one array;
its availability remains false. Accepted rate was 1.9937 simulated Hz, maximum
arrival age 0.480 s. Its B3 acceptance and positive-person witness flags remain
false; this is an initial 180-second cohort, not whole-mission perception proof.

Offline scripts and immutable outputs are under
`/tmp/cse180-startup-prior-01-trial-01-offline/`. The main bag was opened only
after driver completion, recorder exit 0 and collector PIDs disappearing.
Keep existing outputs unchanged when reproducing into a new directory. No
original-workspace build, ROS/Gazebo call or Git operation was performed by
these analyses. Global accuracy, two qualified repetitions, full-route
execution, person scoring and final acceptance remain incomplete.
