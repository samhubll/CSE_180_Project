# F7 cancellation validation, 2 December 2026

Both actual cancellation cases at source `76fb8a60eaafa19c03fd2fb7bff5104fc38df25e32f666713f16833b68ef6c92` reported **cancelled**, stopped and acknowledged cancellation, worker reaping and parameter restoration. Both independent selected-Navigate observers reported `PASS`, and each subsequent ordinary recovery completed eight views and returned home. The runner and candidate assessment exited 0 for both cases; assessments remain `READY_FOR_ROOT_REVIEW` with `acceptance_PASS_claimed=false`. This evidence unit creates no acceptance-gate JSON; root review and recording remain separate.

| Case | Actual trigger and preserved reason | Cancelled mission wall time / views | Independent observer stopped span | Separate fresh stopped span |
| --- | --- | --- | --- | --- |
| Service | `/search/cancel`; `cancel_service` | 13.510176 s / 0 of 8 | 10.188 sim s | 6.660 sim s |
| SIGINT | SIGINT to the verified owned search process; `SIGINT_or_SIGTERM` | 12.305389 s / 0 of 8 | 9.720 sim s | 6.696 sim s |

Both were triggered only after the runner observed an actual newly EXECUTING Navigate under its single-controller precondition. The independent receipts retain the complete cancellation sequence:

| Case / selected UUID | EXECUTING (sim s) | CANCELING (sim s) | CANCELED (sim s) |
| --- | --- | --- | --- |
| Service: `40f72eebbb4699b704668cde8170c22f` | 1620.060 | 1622.442 | 1622.460 |
| SIGINT: `561600957c09480f329a0eecab428811` | 1822.812 | 1823.250 | 1823.253 |

For the service case, the C++ cancellation client recorded request at 1622.430 sim seconds and successful response at 1622.433 s, from one observed service provider. Its `stop_verified=false` and `goal_terminal_verified=false` remain unchanged: a service acknowledgement alone proves neither. The independent observer supplies the separate terminal/stop evidence. The SIGINT trigger is recorded at UTC `2026-12-02T07:06:29.226413Z`; the production reason deliberately retains its generic signal wording. Injection records' `sim_floor_ns` values are lower bounds from the last available mission event, not exact signal/service times.

Neither cancelled mission credits a view or reports a successful return. Their `actions` arrays are empty because cancellation interrupted the worker before its normal result path; the actual executing and canceled UUIDs above are independently observed. Each observer recorded zero executing goals left without a terminal state, zero post-terminal nonzero/invalid commands or odometry, no source gaps and no dropped samples. Stops use the declared 0.02 m/s linear and 0.03 rad/s angular limits, maximum odometry age .5 sim seconds and maximum source gap .3 sim seconds. Silent Spin channels remain `UNVERIFIED`, and older retained terminal UUIDs are kept distinct from these selected goals.

The separate guards measured fresh stopped windows at 1626.660–1633.320 sim seconds (service) and 1827.252–1833.948 s (SIGINT), without invalid samples, earlier nonzero samples or gaps. Both guards' overall action status stays **UNVERIFIED**, because those new captures did not witness a fresh executing goal. Their original files are SHA256-bound by the separate zero proofs; no status was relabelled.

| Ordinary recovery | Completed views | Recorded home XY / yaw error | Wall duration |
| --- | --- | --- | --- |
| After service cancellation | 8/8 | .018174 m / .031099 rad | 179.654270 s |
| After SIGINT | 8/8 | .063361 m / .017123 rad | 171.655484 s |

Both recovery results recorded valid home epochs, successful home actions, stopped odometry and all cleanup acknowledgements. These are actual single-stop recoveries, not full warehouse missions or person-accuracy validation.

Source-history collectors were TERM-interrupted and remain incomplete/nonpassing. Service history ran 14.059595 of 360 planned wall seconds, retaining 13 accepted sources, one historical-TF rejection and four warmup exclusions. SIGINT history ran 12.600106 of 360 planned seconds, retaining 14 accepted sources, three historical-TF rejections, one missing RGB header and one warmup exclusion. Neither is a B3 production pass or positive-person witness.

Raw cases are retained at `/tmp/cse180-validation/20261202-fault-battery-01/F7-service` and `/tmp/cse180-validation/20261202-fault-battery-01/F7-sigint`. Their immutable manifests, runner logs, runtime input hashes and `docs/validation-tools/fault-cases/run-case.sh` entrypoint record the case setup. [The compact evidence JSON](data/fault-F7-validation-20261202.json) includes exact selected-goal traces, the three raw action-status arrays per case, onset/trigger/service records, original guard/history flags, recovery extracts and immutable artifact hashes. Large raw clock/odometry arrays remain in their hashed original files. Only fixed pre-run detector PERFORMANCE/process snapshots are included; the persistent detector log continues growing during later tests.

Extraction command: `ruby /tmp/cse180-save-F7-evidence-20261202.rb`. It verified both source contexts, actual EXECUTING→CANCELING→CANCELED traces, guard hash binding, stopped cleanup and recovery limits. This analysis ran no ROS/Gazebo nodes, builds, Git or acceptance-record commands.
