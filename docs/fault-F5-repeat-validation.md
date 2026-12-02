# F5 repeat: clock-stall handling and ordinary recovery, 2026-12-02

The repeated F5 case met its recorded action, stop and ordinary-recovery checks:
**assessment exit 0**, a deliberate `simulation_clock_stalled` failure with a
canceled active navigation goal, followed by a separate **8/8-view recovery and
verified home return**. The assessment remains `READY_FOR_ROOT_REVIEW` and writes
no automatic acceptance record. This is one fault/recovery case, not a full
mission, person-scoring or final-project acceptance result.

Actual case: `/tmp/cse180-validation/20261202-final-fault-battery-01/F5`.
Tested source identity:
`3bbdc8bb7c7bcefd1708e40f57619d2bc410dfdedf92ccc5532c93f75fe87769`.
The [evidence JSON](data/fault-F5-repeat-validation-20261202.json) pins the actual
manifest, inputs, injection/clock/action/odometry records, exits, recovery and a
sealed prefix of the running warehouse log. The [first F5](fault-F5-first-validation-20261202.md)
remains failed under its original `76fb8a60…` identity; it has not been retagged
or reclassified.

The new [lifecycle scope](lifecycle-launch-validation.md) supplies a bounded
15-second bond timeout with simulated time on both managers. Their actual
pre-motion dumps confirm those values, while the case configuration still has
the independent three-wall-second clock watchdog and unchanged view/home,
localization and person gates. The timeout is not disabled.

| Observation | Actual result |
| --- | --- |
| Pause/unpause replies | Both `data: true` |
| Declared pause hold | 6 wall seconds |
| Pause acknowledgment → unpause command | 6.383760872 wall s |
| Independent adjacent clock gap | 7.847886989 wall s with 0.003 simulated s advancement |
| Fault mission | Exit1, `failed`, `simulation_clock_stalled`, 0/8 views |
| Selected goal | `b329b74414a55695cbf81558f6b4be8f`, EXECUTING → CANCELING → CANCELED |
| Primary action/stop observer | Exit0, `PASS`, matching case identity and selected goal |
| Primary fresh zero odometry | 11.484 simulated s, no invalid/nonzero samples or source gaps |
| Post-terminal commands | 22 samples, none invalid or nonzero |
| Separate ten-wall-second guard | Raw overall `UNVERIFIED`, exit1; separate 9.432-s fresh-zero proof true |
| Fault mission cleanup | Cancellation responses, worker reaping and Nav2 parameter restoration true |
| Ordinary recovery | Exit0, completed 8/8 and home; cleanup/stopped flags true |
| Recovery home error | 0.105367582 m XY /0.087845994 rad yaw, within 0.25 m /0.10 rad |
| Recovery duration | 149.353938609 wall s /139.977 simulated s |

The pause-acknowledgment interval and measured clock gap are different intervals;
neither is presented as an exact six-second physical duration. In the observer's
own wall clock, the first zero command after the clock gap began arrived
3.070752473 s after its last progressing-clock observation; the selected goal's
CANCELED status arrived after 3.087948970 s. Both were stamped with the frozen
simulation time. These are received-observation intervals, not exact internal
watchdog latency. Fresh stopped odometry is established after simulation resumed.

The same composed Nav2 process, PID917678/start7950401, remained alive after the
repeat/recovery. The retained warehouse-log prefix contains no critical bond
failure, managed-node reset or container death and retains one creation of each
manager. Successful recovery required the map/localization/navigation interfaces
again; no process restart was needed in this repeat. This supports survival for
this particular bounded interruption. It does not identify or fix the underlying
upstream crash seen in the first case, or prove every interruption will recover.
No post-F5 live manager query was issued by this documentation task; manager
values come from the pinned pre-motion dumps and surviving launch/process context.

The source-history collector remains exit1, interrupted after16.420555621 wall
seconds, `pass:false`, with one missing-depth and one unavailable-historical-TF
rejection. It recorded 12 empty processed arrays and no positive-box witness.
It is not promoted to a B3 or positive-person stale-input PASS. Likewise, the
separate zero guard's missing selected-action evidence remains `UNVERIFIED`;
its independently recomputed zero window does not rewrite that status.

To reproduce, start the reviewed simulation and same-CID persistent detector,
ensure there is no competing search, and use a NEW directory. The following
reproduction command is documented, not executed again here:

```bash
source scripts/ros-env.bash
CSE180_VALIDATION_TOOLS_DIR=/tmp/cse180-validation/20261202-final-fault-battery-01/tool-view \
  bash docs/validation-tools/fault-cases/run-case.sh \
  --acknowledge-gazebo-validation F5 \
  /tmp/cse180-validation/NEW_F5_REPEAT \
  /tmp/cse180-validation/20261202-lifecycle-scope-live01/detector-owner 0
```

The actual script/source hashes, executable hashes and explicit start index are
pinned in the case evidence. The Search ELF's pre-injection hash is
`d18c51e2fadcc7eed44b9fd69cf776f7637b568bdfa2b4bbc8ee22fb5fd9a3e3`.
After this case completed, a prescribed alpha4-candidate build under the later
`06284cad…` identity overwrote that installed ELF. No exact old ELF snapshot is
known, so its original hash cannot now be independently rehashed; the case's
recorded input hash and `3bbdc8bb…` results remain distinct from the later build.
Keep old directories intact. Full 74/592 missions,
all other required fault/scenario checks, person accuracy and final acceptance
remain separate. The current earlier 16-view trial on this launch failed at
11/16 with `achieved_pose_gate_failed`; this successful one-stop recovery does
not replace that missing 16-view/home check.
