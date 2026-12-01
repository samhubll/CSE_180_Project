# Preparation status

Every live case in this portable unit is **UNRUN**. Bash/Ruby syntax checks do
not establish fault handling, cleanup, source-time correctness or acceptance.

| Candidate | Live status | Required distinction |
| --- | --- | --- |
| F1 unreachable goal | UNRUN | Rejection without EXECUTING cannot satisfy the predeclared ABORTED observer. |
| F2 detector loss | UNRUN | Empty inputs do not prove positive-person stale-input handling. |
| F3 depth loss | UNRUN | Requires actual new RGB, stale depth and source-tagged depth rejection. |
| F4 historical TF | UNRUN | Requires the new same-buffer drop diagnostic; old captures without it remain unverified. |
| F4 missing chain | UNRUN | Startup-only; cannot replace the positive historical case. |
| F5 clock stall | UNRUN | Requires an observed active goal and actual clock gap. |
| F6 AMCL covariance | UNRUN | Does not exercise an epoch discontinuity. |
| F7 service cancellation | UNRUN | Requires actual selected-goal terminal and fresh stopped odometry. |
| F7 separate SIGINT | UNRUN | A distinct fresh mission; same independent cancellation requirements. |
| Ordinary recovery after each case | UNRUN | Requires actual eight-view completion and return-home evidence. |

`READY_FOR_ROOT_REVIEW` is an offline assessment of declared observations. It is
never an acceptance PASS. Interrupted C++ collectors retain their incomplete,
nonpassing results. Failed preconditions, missing JSON, timeout or surviving
processes remain explicit and require investigation.

The scripts were copied from the prepared local candidates listed in
`original-candidate-sha256.txt`. The portable unit changes environment/helper
resolution, supports a configurable diagnostic build directory, captures the
actual AMCL profile without changing it, preserves safe wait handling, and
uses bounded SIGTERM plus actual exit/metadata evidence for the F4 recorder.

Syntax/path checks and the inspector's offline diagnostic-predicate self-test\nwere performed for this unit; synthetic predicate inputs are not live evidence. No live
case, ROS/Gazebo command, project build, signal injection or Git operation was
performed while preparing it. The F4 CDR inspector remains unrun against an
actual retained bag.
