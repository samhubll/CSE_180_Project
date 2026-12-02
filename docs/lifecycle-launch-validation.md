# Bounded lifecycle grace during a simulation pause

The first [global-clock pause case](fault-F5-first-validation-20261202.md)
correctly stopped search, but failed its ordinary recovery. Nav2 reported a
four-second missing collision-monitor heartbeat, reset its managed nodes and
then lost the shared component process during reconfiguration. The crash's
underlying cause is unproven; the original failed case is retained.

The project XML launch now scopes manager-only parameters before including
the existing course warehouse launch. Both managers receive simulated time
and a **15-second bond timeout**. Search keeps its independent **three-
wall-second clock watchdog**, motion limits, view/home gates and perception
checks. Stock course composition and respawn choices remain unchanged.

This bounded grace is intended to avoid the observed six-second-pause reset
trigger. It does not repair the upstream crash or establish recovery after
every possible interruption. The installed course/Nav2 launch declarations
do not pass their normal `params_file` to the managers, and the timeout is
constructor-cached; the override must apply at launch rather than through a
live parameter update.

Source identity:
`3bbdc8bb7c7bcefd1708e40f57619d2bc410dfdedf92ccc5532c93f75fe87769`.
The [build record](data/lifecycle-launch-build-20261202.json) pins actual logs,
XML results and pre-motion manager dumps. The prescribed build passed;
**143 search checks passed with no failures/errors/skips**, and the three
detector checks passed with one existing skip. The extra search check includes
the installed XML resource. Twenty-eight offline frontend/parameter-scope
checks and byte-exact resource installation also passed.

Actual fresh-world dumps independently report `bond_timeout:15.0` and
`use_sim_time:true` on **both** managers before movement. The first fresh
16-view trial on this launch failed at **11/16**, `achieved_pose_gate_failed`,
without a verified home return; a new 16-view/home success remains required.

The [fresh F5 repeat](fault-F5-repeat-validation.md) met its recorded clock-stall,
selected-action cancellation, stopped-odometry and ordinary recovery checks:
assessment exit0, followed by **8/8 views and verified home**. The original
container survived this interruption; the first failed F5 remains unchanged.
This one-stop recovery does not replace the incomplete 16-view trial or prove
the upstream crash fixed. The earlier F1/F7 observations retain their original
deployment identities; affected final-launch checks need fresh evidence.
Full missions and final acceptance remain incomplete.
