# Stable navigation arrival: implementation awaiting live acceptance

The new C++ `search::StableGoalChecker` keeps Nav2's action active until the
current goal pose and stopped speeds remain valid for **one continuous simulated
second**. It extends Nav2's stopped checker, rechecks current XY even when the
upstream checker latches position, and retains upstream dynamic tolerances.
Configured stopped limits are 0.01 m/s and 0.02 rad/s. Search still applies its
independent waypoint, heading, stationary-image and home gates.

This addresses the retained braking trial: pose and speed briefly met the
proposed stopped limits, then AMCL corrected the position outside the target
about 0.14 simulated seconds later. It does not establish a localization
accuracy improvement. See [the failed trial](spin-braking-live-validation.md).

Nav2 resets goal checkers on same-goal replans. Recent continuous evidence may
carry across a reset only for the identical normalized goal and unchanged
criteria, with at most 0.25 simulated seconds between valid samples. A changed
pose, tolerance, invalid input, clock rewind or stale gap clears evidence.
The API cannot distinguish an identical new action from a replan; recent valid
physical-arrival evidence may carry for either. Scan images still require their
own fresh post-settle timestamps. No prior images earn new-view credit.

The checker requires positive, active simulated ROS time. Its `settle_duration`
defaults to 1.0 seconds, is bounded to [0.1,3.0], and is read-only during execution;
an unsupported mutable predeclaration is rejected. Search's existing wall
watchdogs and bounded attempts remain active.
The plugin library, export XML and effective controller parameters must be
recorded alongside the search executable in final runtime evidence.

The prescribed second build passed under source identity
`b87712607f9690e899caf841473e235290dee5682f6d7ace67d0311f5a1abcdd`:
**165 search checks, zero failures/errors/skips**; detector checks report three,
zero failures/errors and one existing skip. The installed library, descriptor
and ament plugin resource hashes are pinned in the
[build evidence](data/goal-stability-build-20261202.json).

The first prescribed build compiled and installed successfully under its
separate `547a496b…` identity, but Cppcheck reported one syntax error at a `TEST`
macro inside the anonymous namespace. Root moved only the namespace boundary
after the helpers; test logic was unchanged. The original failed check logs
remain intact and are not relabelled as the passing second build.

The original standalone source passed **13 pure C++ tests**, including transient
0.14-second entry, continuous one-second acceptance, bounded repeated same-goal
replans, identical-action semantics, policy changes and invalid/backward clocks.
The isolated shared library linked with no undefined symbols. Its class factory
registered and created the checker, retained the inherited tolerance getter and
failed closed without an initialized clock, without ROS initialization or a
node/executor. Replan tests exercise the pure carryover policy; they do not prove
live ControllerServer reset or dynamic-callback integration.

GoalChecker receives unstamped pose/velocity estimates, so dwell alone cannot
prove fresh AMCL/odom updates or independent source images. Existing Search
freshness, localization, view and home checks remain necessary. Actual controller
plugin loading and repeated 16-view/home acceptance remain **pending in this
packet**; no runtime, mission or final-acceptance PASS is claimed here.
