# F1 unreachable-goal validation, 2 December 2026

The actual predeclared F1 run deliberately requested map goal **(1000, 1000, yaw 0)** in Gazebo, with simulated time, a 10 wall second action deadline and at most two attempts. Both real Navigate attempts executed and aborted. The mission correctly reported `failed/action_navigate_aborted` after **13.903423 wall seconds**, completed **0/8 views**, stopped, and acknowledged cancellation, worker reaping and parameter restoration. It did not report successful exploration or home return.

All evidence binds source `76fb8a60eaafa19c03fd2fb7bff5104fc38df25e32f666713f16833b68ef6c92`. The immutable declaration is `/tmp/cse180-validation/20261202-fault-battery-01/F1/manifest.json`; the exact outer invocation is `/tmp/cse180-validation/20261202-fault-battery-01/run-F1.sh`. The reviewed runner and candidate assessor exited 0, with all eight assessment checks true and status `READY_FOR_ROOT_REVIEW`. Their original `acceptance_PASS_claimed=false` remains unchanged. This document writes no acceptance-gate JSON; root review and acceptance recording remain separate.

The independent C++ observer reported `PASS` and `pass_expected_action_and_stop=true`. Its selected UUID was the first newly EXECUTING Navigate after capture clock startup, under the runner's single-controller precondition. The retained status window distinguishes both new attempts from three older retained SUCCEEDED goals:

| Actual new Navigate UUID | EXECUTING receipt (sim s) | ABORTED receipt (sim s) |
| --- | --- | --- |
| `f8e3cb51a2372307d10ff8c1ea716dcc` (selected) | 1192.110 | 1192.122 |
| `c8f65c1dbfec20ceda20ae4af406bc06` | 1196.151 | 1196.175 |

The observer saw no executing goal left without a terminal state, no post-terminal nonzero/invalid commands or odometry, and no post-terminal odometry gap. It measured 9.576 sim seconds of fresh continuous stopped odometry after the mission terminal, using the declared limits of 0.02 m/s linear speed, 0.03 rad/s angular speed, 0.5 sim seconds maximum odometry age and 0.3 sim seconds maximum source gap. Its silent Spin action channel remains `UNVERIFIED`; the selected Navigate/stop result does not prove the absence of unseen action messages.

A separate post-result capture established **7.740 sim seconds** of fresh continuous stopped odometry, from 1199.052 to 1206.792 sim seconds, with zero invalid samples, earlier nonzero samples or source gaps. Its overall action-observer status remains **UNVERIFIED**, because that fresh capture did not witness a new executing goal. `zero-proof-10.json` records this distinction explicitly and pins the original guard's SHA256; no status was relabelled.

After the fault case, an ordinary recovery mission completed **8/8 views**, returned to its recorded home with XY error **0.029424 m** and yaw error **0.013210 rad**, stopped, and acknowledged all cleanup checks. Recovery took 181.802785 wall seconds. This confirms the measured single-stop recovery, not a full warehouse mission.

The separate source-history collection was stopped with TERM after **14.390127 of 360 planned wall seconds**. It retained 19 accepted sources, two historical-TF rejections and one warmup exclusion. Original flags remain `collection_completed=false`, `interrupted=true`, `pass=false` and `b3_motion_source_contract_pass=false`. It is not B3 production acceptance, a positive-person witness or a complete perception measurement.

[The evidence JSON](data/fault-F1-validation-20261202.json) retains the selected goal, all four actual action-status arrays, extracted mission/action/stop/recovery fields, original partial-history and guard flags, fixed detector-before inference snapshot, runtime input hashes and immutable artifact hashes. Large raw clock/odometry arrays remain in their hashed original files. The persistent detector log was not hashed because later fault tests continue appending to it.

The extraction used `ruby /tmp/cse180-save-F1-evidence-20261202.rb`. It checked source identities, both EXECUTING→ABORTED records, exact guard hash binding, stopped cleanup and recovery limits without executing ROS/Gazebo, builds, Git or acceptance-record commands. Positive person accuracy, other failure profiles, complete mission/coverage and final-project acceptance require their own evidence.
