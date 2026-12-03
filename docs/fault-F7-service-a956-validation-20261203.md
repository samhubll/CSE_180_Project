# F7 service cancellation at source a956

The closed service-cancellation case passed its recorded checks at source
`a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`.
It cancelled the actual executing Navigate, reported `cancel_service` with
0/8 views and stopped cleanup, then completed a separate 8/8-view/home recovery.
The runner, assessment and sequential guard passed. The assessment remains
`READY_FOR_ROOT_REVIEW`, with `acceptance_PASS_claimed=false`.
**The F7 group is incomplete until the separate SIGINT case is reviewed.**

| Observation | Measured result |
| --- | --- |
| Fault mission | Cancelled, exit1, 13.955418 wall s, 0/8 views |
| Selected Navigate UUID | `f55ea296d4f7d96a7d97deb65ff9d90d` |
| EXECUTING / CANCELING / CANCELED | 733.305 / 736.935 / 736.950 sim s |
| Service request / successful response | 736.911 / 736.932 sim s |
| Primary action/stop observer | PASS; 15.840 sim s of zero odometry after mission terminal |
| Separate fresh stopped proof | 8.748 sim s, 745.416–754.164 s |
| Ordinary recovery | Completed 8/8, exit0, 260.051321 wall s |
| Recorded map home error | 0.074129464 m XY / 0.055038537 rad yaw |
| Actual Nav2 parameter readback | All seven restored in both fault and recovery scopes |

The cancellation client only acknowledges the request. Its original
`stop_verified=false` and `goal_terminal_verified=false` are retained; the
independent observer supplies actual terminal/stop proof. It recorded no
post-terminal nonzero/invalid commands or odometry, no source gaps, no dropped
samples and no executing goal left without a terminal. Silent Spin remains
UNVERIFIED. The separate zero-only guard also remains UNVERIFIED/exit1; its
SHA-bound fresh-zero proof is true, without relabeling that raw guard.

Both finalized recording scopes passed NativeV2/CameraV5 checks and retained
all14 raw topics. They contain 31 and 496 saved empty processed-image arrays,
respectively, with zero nonempty arrays. These counts establish no positive
person/marker behavior or localization accuracy. The source-history probe
remains interrupted/nonpassing: exit1, 14.250107 of 600 planned wall seconds,
`pass:false`, `collection_completed:false`, A4/B3 false and no positive box-header
witness. It is not promoted to a B3 pass.

Before hashing evidence, the independent review checked the closed service
scope's selected inodes for writable descriptors and all eight guarded mission/
capture PIDs were absent. The additional saved PID files and runner were also
absent. No SQLite/raw-bag query, build, live ROS/Gazebo call, production edit or
Git action was performed. The active SIGINT case and growing world/detector
logs were not read.

This uses the fresh resumed world. Earlier a956 short qualifications remain
historical source-lineage evidence; fresh startup defaults do not repair the
old northwest failure. This is one service fault/recovery unit, not full F7,
positive epoch F6, all-fault, E7 or full-mission acceptance. Home errors above
are recorded map-frame residuals, not an independent Native accuracy result.

The [JSON evidence](data/fault-F7-service-a956-validation-20261203.json) pins
actual results, goal transitions, original flags, parameter values, metadata,
closure proof and the reproducible offline extractor. Raw case:
`/tmp/cse180-validation/20261203-amcl-lfp-fresh-basic-fault-battery-01/a956-basic4-01-F7-service`.
