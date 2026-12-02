# Effective-track live calibration validation

The fresh source 713 calibration met its declared scan/encoder scale and straight
distance checks. An independent closed-data check also found a genuinely stopped
final tail. **This is not a full mission, person-localization or coverage PASS.**
The subsequent mission uses a separate fresh world and separate evidence.

Source identity:
`7132444e9f3256c3976f0610ae8d735dba16d157ffecf75ad1bda66f0b705f9d`.
Actual build and 216 search checks passed. Raw evidence is under
`/tmp/cse180-validation/20261202-effective-track-01/{calibration,analysis-01}`.

The candidate changes only the Gazebo DiffDrive plugin's effective track from
0.233m to0.246474077m. Physical wheel centers, collision geometry, inertial data,
friction, sensors, frames and0.03575m wheel radius remain unchanged. This affects
the plugin's command/integration model; it is not a truth-derived TF/pose offset.
The value came from16 earlier scan-only yaw fits, frozen before independent
native scoring. The actual running RSP `robot_description` was retrieved and
semantically checked against installed stock XML and the pinned calibration
specification: exactly that one plugin field differs. The ordinary configured
nonzero-covariance startup prior published once and completed; no native pose
initialized or repaired production localization.

## Declared protocol and observed measurements

Before motion, root declared four private MRTP Spins`+π/2,−π/2,−π/2,+π/2`, then
Backup1m at0.15m/s in the initial clear room. Each selected scan-interval
encoder/scan yaw ratio had to lie in[0.99,1.01]. Straight odometry/native net
distance ratio had the same limits. Native Spin translation had to remain below
0.02m. Existing map/truth-free scan registration support, residual and ambiguity
gates were unchanged; all four accepted R8 lever-compensated fits had168–169
support and median residuals below0.008m. Estimates were saved before native
post-scoring. Native information never selected the fitted angle or commands.

| Spin | Scan yaw / encoder yaw, rad | Encoder / scan | Scan-versus-native yaw error, rad |
| --- | --- | --- | --- |
|1 |+1.559707 /+1.565553 |1.0037481 |0.001342 |
|2 |−1.555593 /−1.563964 |1.0053816 |0.003675 |
|3 |−1.551993 /−1.556754 |1.0030678 |0.000633 |
|4 |+1.523707 /+1.529949 |1.0040961 |0.000016 |

All four scale checks passed, with correct directions. Maximum native horizontal
excursion over an entire Spin action was0.00046436m, below the predeclared0.02m
bound. Ratios compare actual interior scan stamps, not an assumption that each
physical motion was exactly the requested90degrees. Individual final heading
or immediate stopping accuracy is not certified by these ratios.

Backup's actual worker interval454.002–461.097sim seconds gave odometry net
distance1.002540037m and native distance1.002539729m: ratio**1.0000003073**,
inside[0.99,1.01]. The command was1m; these are observed interval distances.
After worker success, the robot physically traveled another**0.057150056m**
before the late stopped pose. Full backup-start-to-tail distances were
1.059690042m odometry /1.059689786m native, ratio1.0000002418. This additional
diagnostic preserves post-result coasting rather than equating action success
with an immediate physical stop.

## Independent final stopped tail

The original interval adapter did not establish a post-terminal stopped window.
A separate Ruby reader opened only the closed calibration SQLite file and native
JSONL after driver, recorder and native exits were0 and their PIDs were dead.
It checked the exact common final window**576.222–579.222sim seconds**:

- 172 actual native poses span the full 3.000 sim seconds, maximum source gap 21 ms.
  XY/yaw excursion and every consecutive measured XY/yaw rate were0. Native
  arrival-clock minus source-header time ranged−9ms to+3ms.
- 85 raw odometry samples bracket the same window at 576.216–579.240 s, maximum
  gap36ms. Every XY and yaw twist was0, frame`odom`, child`base_link`; finite
  poses and unit quaternions were checked. Recorded receipt-minus-header ages
  ranged−6ms to+6ms. Real boundary brackets are within50ms, with no extrapolation.

Both streams meet the unchanged stopped limits0.02m/s and0.03rad/s. This window
begins115.125sim seconds after Backup's worker result. It proves a late stopped
tail, **not stopping latency or a stopped condition at every earlier pause**.
Native velocity here is a finite difference of real source poses, not a
fabricated native twist field.

## Recording, supervision and limits

All five workers, the guardian, raw recorder and fixed180wall-second native
capture exited0. NativeV2 recorded9654 samples, completed normally and passed
recording checks; its `mission_interval_covered:false` is retained because this
was a fixed-duration calibration, not a mission-result capture. The raw bag
retains clock, odometry, scan, TF/static TF, map, AMCL, cmd_vel and Spin/Backup
action statuses. Recorder/driver/native PIDs were inactive and no recording
descriptors remained open before SQLite inspection. The active fresh mission
bag was never read.

The parent guardian bounds each worker at60wall seconds, owns PID/start tokens,
and closes its mission-lock descriptor in persistent children. On timeout or
failure it requests action-specific v2 cancellation before signaling/reaping
the worker and starts no further action. That branch was not needed in this
run. Cancellation acknowledgement and the declared3wall-second quiet intervals
are not physical-stop evidence. Actual worker/cancel hashes are retained:
`5d8b91310216c22a4fd595e265155731bf173598ec1c42ece8d17caaf6f0b1c6`
and`e515116ddb66ad9f65c026352fe9c7e7dd70d2615ee6e5038c209c6ac19ca0a3`.

Declared physics target was1.0, step0.003s and gravity`(0,0,−9.8)`; this packet
does not invent an achieved real-time rate or a readback for the later mission
world. Four short rotations and one straight move cannot establish global AMCL
accuracy, final route coverage, person recognition or home-return performance.
Old failed runs remain adverse; fresh mission validation remains required.

[Evidence JSON](data/drive-calibration-live-validation.json) retains the original
protocol, actual RSP/prior proof, scan fits and timestamps, interval/native
measurements, post-result coast, independent stop proof and immutable hashes.
Commands were the root-owned calibration `run.sh --acknowledge-gazebo-calibration`,
the frozen scan-only analysis adapter recorded in`analysis-01/manifest.json`,
then`ruby /tmp/cse180-effective-track-stop-tail-20261202.rb` for the independent
closed-data stop check. No production edits, project build, live ROS/Gazebo call
or Git operation was performed by this evidence analysis.
