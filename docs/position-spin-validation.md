# Position arrival followed by heading alignment

The C++ mission now separates a position-only MRTP `GoToPose` from a subsequent
MRTP `Spin` when the required heading has not been reached. The normal
alignment phase starts after successful navigation, a fresh actual outer-xy
check and stopped odometry. It consumes no retry by itself. After Spin, the
existing achieved xy/yaw and stopped checks precede settling, source-image
credit or home completion. Failed actions and pose corrections retain the
shared bounded budget.

The [retained preceding trial](local-scan-live-validation-20261202.md) motivates
this change. Its tight navigation first sampled xy ≤0.02 m with yaw error
2.384342 rad; its first joint xy/yaw sample came 85.932 simulated seconds later.
The corrective navigation entered the inner xy region but never met the joint
condition before aborting. These were intermittent moving entries, not a
continuous stationary hold or proof that the new sequence will succeed.

Position navigation keeps inner xy `min(0.10 m,0.4×outer gate)`, progress radius,
unlatched xy and the existing critic transition distances. Nav2's position-phase
yaw allowance is **3.2 rad**. Actual view yaw remains **10°**, home yaw **0.10
rad**, and every existing xy, stationarity, source-time depth/TF, image-count,
settling and dwell gate remains required. All six original Nav2 parameters are
snapshotted and restored. Home's navigation-success flag records position-action
success; completion also requires the actual final home pose and stopped state.

## Build and checks

Candidate source identity:
`8d245bfe7bf56b760884ab49a72c17297bce6e738d6b03ce3166b297367ac94c`.
The [build evidence](data/position-spin-build-20261202.json) retains actual
commands, logs, test XML and hashes. The prescribed build exited 0; scoped
test/check exits are `0 0 0`. Search reports **142 tests, zero errors,
failures or skips**. Detector reports three checks with zero failures/errors
and one existing skip. The isolated mission suite reports **50/50**; its new
regressions reject wrong-heading position arrivals for both views and home.

## Fresh Gazebo integration

`/tmp/cse180-validation/20261202-position-spin-live01/protocol.json` declares
two actual waypoints, all **16** views and successful recorded-home return
within **0.25 m /0.10 rad**, stopped motion and cleanup. Its `run.sh` arms raw
scan/TF recording, native physical-pose recording and exact processed-source
camera capture before movement. All camera sources are saved for this short
trial, including explicitly empty detection arrays. Each recorder's completion,
identity, coverage and exit must be checked separately from the mission exit.

The run failed **8/16** with `achieved_pose_gate_failed` after two tight
position/heading sequences. The spins reached yaw, but localized xy shifted
outside the unchanged gate. Native root translation was below 0.2 mm in those
event-time intervals; reconstructed map position shifted 4.69/12.01 cm. The
[complete record](position-spin-live-validation-20261202.md) preserves the
timing limitations and failed return. No successful intervention, full route,
person accuracy, coverage or final-acceptance result is claimed.
