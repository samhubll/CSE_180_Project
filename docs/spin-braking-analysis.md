# Spin braking: measured tail and prospective change

The last corrective Spin in the alpha4 trial succeeded as an action, but the
stopped pose failed the unchanged viewing gate: XY **0.038220903 m**, yaw
**0.189173532 rad**, exceeding 10°. The saved native robot pose confirms physical
rotation after the success event; this is not explained solely by a map shift.
This analysis covers one actual spin, not a successful parameter intervention.

Actual run: `/tmp/cse180-validation/20261202-alpha4-candidate-01/trial-01`,
identity `06284cad86348ff62c78e28615c2f5504ac0d9989ca44d680953108ff2ce9571`.
The [evidence JSON](data/spin-braking-analysis-20261202.json) pins the SQLite bag,
native capture, event/result files, actual parameter dumps and offline decoder/
analysis outputs. Native robot truth is used only for this offline validation.

The actual dumps report Spin minimum/maximum speed **0.4/0.6 rad/s**, angular
acceleration 0.5 rad/s² and 10 Hz cycles; the open-loop smoother runs 20 Hz with yaw
acceleration/deceleration ±0.5 rad/s². The installed behavior package is 1.3.12.
That version accumulates local-frame yaw, calls stop and returns success once
remaining rotation is below 1e-6, and otherwise clamps
`sqrt(2 * acceleration * remaining)` between its minimum/maximum speeds.
Thus the nonzero minimum can prevent a slow approach to the goal.
[Nav2 Spin 1.3.12 source](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_behaviors/plugins/spin.cpp)

| Measured boundary | Simulated time /result |
| --- | --- |
| Last received −0.4 rad/s command | 1874.871 s |
| First reduced command, −0.375 rad/s | 1874.943 s |
| Mission Spin-success event | 1875.126 s; odometry still −0.2778 rad/s |
| First received zero command | 1875.624 s |
| First zero angular odometry | 1875.687 s |
| Last floor command → stop | 0.157270693 rad native /0.162204000 rad odometry |
| Success event → stop | Another 0.071860927 rad native /0.073809000 rad odometry over 0.561 s |
| Failed gate at 1876.173 s | Native yaw −0.182421453 /source-time TF map yaw −0.189173532 rad |

These are angle magnitudes for a negative turn. Constant deceleration from
0.4 rad/s at 0.5 rad/s² gives an **ideal 0.16 rad** stopping angle. The measured
0.15727 rad after the last floor command is consistent with that mechanism.
Command timing uses bag receipt times because `/cmd_vel` is unstamped. The bag
contains neither raw `/cmd_vel_nav` nor Spin action status; the mission event
follows worker completion and is **not** an exact server-terminal timestamp.
No exact zero-request-to-stop angle or pure braking-causation proof is claimed.
Yaw interpolation uses the retained neighboring source samples; these timings
also include message/control sampling effects.

Across the final turn, relative odometry rotation was 1.0531 times native rotation.
From the last floor command to the gate, map←odom yaw shifted +0.012212749 rad,
partly counteracting negative overshoot. Final map/native yaw differed by only
−0.006752079 rad. Those effects coexist with the much larger physical stopping
tail; a single spin does not estimate general odometry noise or validate alpha4.

A minimum 0.1 rad/s has an **ideal 0.01 rad** stopping angle under the same assumed
deceleration. That is a reason to test it, not a measured result. The separate
fresh-world candidate restores alpha4 to 0.2 and changes the Spin minimum to 0.1;
its live validation is **UNRUN in this analysis snapshot**, with results to be
recorded separately under `/tmp/cse180-validation/20261202-spin-braking-01`.
The 0.001 alpha4 trial remains failed. Gates, person thresholds, source-time TF,
full mission and home acceptance are not relaxed or established by this analysis.

Offline reproduction, using the preserved inputs and helpers, requires no ROS
initialization, playback, publication or movement:

```bash
ruby /tmp/cse180-final-spin-analysis-20261202/decode.rb
ruby /tmp/cse180-final-spin-analysis-20261202/analyze.rb
```

These commands regenerate only the `/tmp` decoded/summary outputs. The frozen
versions and raw-file hashes are pinned in the evidence JSON; no live trial was
started, production source edited or build run by this documentation task.
