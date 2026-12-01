# Tight navigation goals: measured stall and focused trial

The new goal-angle policy is an engineering correction awaiting live validation.
It does not relax waypoint, stationary-view, person-scoring or home-return gates.

The [fresh laser-profile run](data/laser-profile-fresh-start-failure-20261201.json)
finished only 9/16 required views. Its first tight transit needed 151.54 wall
seconds and repeated controller progress failures. After the next successful
spin, localization moved outside the 0.05 m position gate: the corrective
request began at 0.216250 m xy error and 0.080492 rad yaw error, then aborted.
The independent comparison also measured map/world error up to 0.530521 m;
this is a separate unresolved localization limitation.

The installed Nav2 MPPI configuration enables final-yaw scoring within 0.5 m.
The [Nav2 1.3.12 GoalAngleCritic implementation](https://github.com/ros-navigation/navigation2/blob/1.3.12/nav2_mppi_controller/src/critics/goal_angle_critic.cpp)
checks current position against that activation radius before scoring trajectory
yaw. Its parameter is dynamic in the installed parameter handler. For a
differential-drive base that needs to turn away from its final heading to
correct lateral error, this early yaw cost can oppose the required approach.
That is the implementation rationale, not an isolated causal proof of the
recorded abort.

For each Navigate action, C++ now sets
`FollowPath.GoalAngleCritic.threshold_to_consider` to its existing inner XY goal:
0.10 m for ordinary/home goals, 0.020 m for 0.05 m-gate goals and 0.012 m for
the remaining 0.03 m-gate goal. Final-yaw scoring becomes available inside
that position region. The existing stateless goal checker still requires
both position and yaw; independent stationary/image-time view gates still
apply. Home uses its own 0.10 m activation radius rather than inheriting a
previous tight goal's smaller radius.

The controller snapshots, applies and checks acknowledgments for five
parameters: XY tolerance, yaw tolerance, goal-checker statefulness, progress
radius and goal-angle activation radius. Partial/rejected configuration fails
explicitly. Final cleanup attempts restoration and requires acknowledgments
for success; missing acknowledgments leave cleanup unverified. Existing
action and progress wall/time bounds are unchanged. New C++ checks replay the observed
lateral-offset activation case and the tight-to-home transition; they do not
simulate MPPI or establish live convergence.

The prescribed build and scoped package checks passed before the fresh two-stop
trial. Its new output directory is
`/tmp/cse180-validation/20261201-goal-angle-01`. `manifest.json` and
`declaration.json` predeclare the source identity, unchanged strict gates and
independent diagnostic limits. This trial explicitly retains the experimental
three-key AMCL laser profile from fresh02 to reduce changes in the comparison;
that profile is not a production default or validated accuracy solution.
Live outcome, actual parameter restoration and source-time evidence must be
recorded after completion. A passing subset would still not satisfy the full
mission, added-person, fault, PDF or workspace-package acceptance checks.

The [actual build/check record](data/navigation-goal-angle-build-20261201.json)
retains the source identity and log hashes: 135 search checks, zero failures,
errors or skips; three detector checks, zero failures/errors and one existing
skip. Live convergence and complete mission acceptance are still pending.
