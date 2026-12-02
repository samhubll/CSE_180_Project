# Goal-angle runtime comparison, 2026-12-02

The one-field disabled-critic diagnostic **completed 8/8 views and returned
home**, but its first navigation attempt still timed out. This is mixed
one-stop evidence, not a validated production profile, two-stop/16-view pass,
full search, reliability measurement or causal result.

Both runs used source identity
`b87712607f9690e899caf841473e235290dee5682f6d7ace67d0311f5a1abcdd`.
The predeclared comparison temporarily set
`FollowPath.GoalAngleCritic.enabled` from true to false. The inner XY limit
0.02 m, stopped limits 0.01 m/s and 0.02 rad/s, one simulated second of
continuous qualification, two attempts, 60-wall-second navigation deadlines,
and normal view/home/perception gates stayed unchanged. Actual parameter
dumps before and after the comparison differ only in the restored enabled
field, false →true; restoration returned exit 0.

The [evidence JSON](data/goal-angle-comparison-20261202.json) pins the raw
results, protocols, parameter dumps, closed bags, native stream and offline
calculations. SQLite was opened only after recorder exit files existed and
the corresponding recorder PIDs were gone.

## Observed navigation and convergence

| Run | First tight Navigate | Second tight Navigate | Mission |
|---|---|---|---|
| Enabled baseline, `20261202-goal-convergence-diag-01` | Timeout, 60.019339 wall s | Timeout, 60.005219 wall s | Failed, 0/8 |
| Disabled comparison, `20261202-goal-angle-disabled-diag-01` | Timeout, 60.016095 wall s | Success, 8.867326 wall s | Completed, 8/8 plus home |

These are supervised action durations. The successful second worker itself
reported 8.094668 wall /3.783 simulated seconds. The completed comparison
took 177.401337 wall /148.347 simulated seconds. Search reported successful
home navigation, home XY error **0.032521295 m**, yaw error
**0.027162578 rad**, stopped motion and all three cleanup fields true.
No separate action/stop observer was used for this diagnostic.

Closed-bag reconstruction interpolates recorded map←odom at each odometry
source stamp and composes its recorded position. It is not instrumentation
of the exact Nav2 goal-checker queries. Contiguous runs require every
sample to satisfy the selected conditions, with no source gap over 0.25 s;
no missing TF bracket is extrapolated.

| Captured interval | Inner XY occupancy | Inner XY plus strict stopped condition |
|---|---|---|
| Enabled baseline's captured span, 2,125 paired samples | 171 samples; longest 4.644 simulated s | 24 samples; longest **0.396 s** |
| Disabled attempt 1, 1,383 samples | 185 samples; longest 3.024 s | **Zero samples** |
| Disabled attempt 2, 196 samples | 33 samples; longest 1.152 s | 33 samples; longest **1.152 s** |

All 196 samples during the successful second attempt met the stopped-speed
limits; its position crossed inside 0.02 m near the end. Disabling this
critic therefore did not remove the first-attempt convergence problem.
The baseline's long inner-position episode contained substantial rotation
toward the requested yaw, but rotations also occurred outside that inner
region. Trajectories alone do not identify which critic caused them.

The baseline's looser diagnostic comparison—outer 0.05 m XY and Search's
0.02 m/s /0.03 rad/s stopped limits—held for at most 7.992 simulated s.
That calculation omits view yaw, settle/dwell and source-image conditions;
it is not a claim that a view or mission should have passed.

## Actual source/native comparison

Native recorder v2 exited 0 and independently passed recording checks:
**10,902** finite, strictly increasing exact robot-root rows from
1295.172–1469.067 simulated seconds, maximum gap **21 ms**, recorded
bytes/hash matching its metadata, and the mission interval covered. This
was an actual `completed` terminal recording. It does **not** test v2's
new `cancelled` terminal path; that live witness remains separate from its
47 offline assertions.

All **28 distinct credited image-source poses** across the eight views
passed the recorded map XY/yaw, stopped-speed, settle/dwell, distinct-image
and finite source-time TF checks. Native poses were interpolated at those
exact source stamps with brackets no farther than 50 ms. Robot-base
map/native XY error was median **0.060990798 m**, P95 **0.070743827 m**,
maximum **0.070772169 m**; yaw error was median **0.010509730 rad** and
maximum **0.016736398 rad**. These are robot localization observations,
not person-position accuracy or camera visibility evidence. Raw RGB/depth
images were not recorded by this comparison bag.

At the last reconstructed source of the successful Navigate, map-to-target
XY error was **0.017413129 m**, while native robot-to-target distance was
**0.078827872 m** and map/native error was **0.061415718 m**. Thus success
of the map-frame gate does not establish physical accuracy within 0.02 m
or 0.05 m. No native pose was supplied to localization, goals or detections.

## Separate retained failures and limits

The enabled baseline was declared as a 25-wall-second recording. Its initial
SIGINT did not close the recorder; root verified its PID/start identity and
sent TERM. Actual recorder log start-to-stop duration was **97.229052839
wall seconds**, with a **77.973 simulated-second** bag span. Its exit 0
and closed metadata are retained, along with this deviation. The bag starts
after the mission starts and ends before the second timeout, so the quoted
baseline occupancy covers only its captured span.

The older cancelled 16-view trial at
`20261202-stable-goal-02/trial-01` is a different cohort. Its recorder exit
134/database-lock failure and native-v1 failure remain unchanged in the
[separate validation record](stable-goal-live-validation.md). The later
closed baseline and completed native-v2 run do not repair that evidence.

The runs reused the world, robot/localization state and particle-filter
history, and had different actual starting states. Parameter changes and
new actions also reset controller state. They are not independent repeated
trials or an isolated causal experiment. Keep this successful one-stop
diagnostic separate from source/profile promotion. Any adopted change needs
a new frozen profile/source identity and the required repeated two-stop
16-view/home checks before full-mission evidence. No production source,
configuration, ROS/Gazebo call, build or Git operation was performed to
prepare this analysis.
