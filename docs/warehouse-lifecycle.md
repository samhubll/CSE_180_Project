# Owned warehouse startup and shutdown

The project launcher now owns its Gazebo/Nav2 process session and records
cleanup evidence. Actual TERM and terminal Ctrl-C tests both left **zero live
owned processes**, while preserving the separate RViz process. This verifies
launcher lifecycle behavior; it does not establish mission completion, person
accuracy, coverage or final acceptance.

From the repository root inside the course container, start the warehouse:

```bash
bash scripts/project.sh warehouse
```

Logs default to a fresh `/tmp/cse180-warehouse/<UTC timestamp>/` directory.
To choose an evidence directory, use a new absolute path:

```bash
bash scripts/project.sh warehouse /tmp/cse180-warehouse/my-new-run
```

The launcher refuses to overwrite an existing evidence directory. Extra course
launch arguments follow that directory. It appends `use_rviz:=False` and
`use_sim_time:=true`, and uses the project
[warehouse profile](../search/config/warehouse.yaml). These lifecycle tests
recorded those arguments; they did not independently audit every node's clock
parameter. The fresh `final01` world reached managed Nav2 readiness, separately
from later motion/mission health results. Its subsequent fresh heading-handoff
smoke failed with `localization_recovery_attempts_exhausted` and **0/16 views**;
the lifecycle evidence does not turn that failure into a mission PASS.

Press **Ctrl-C in the warehouse terminal** to stop that owned simulation.
For automated TERM shutdown, the live test verified the owner's PID and
`/proc` start token before signalling it. Ownership records are in `owner.pid`,
`owner.start_ticks`, `session.ready`, `process-events.tsv`, `survivors.tsv`,
`live-survivor-count` and `final.exit`; Gazebo/Nav2 output is in `launch.log`.
An existing simulator or competing project owner causes a read-only refusal;
the launcher does not adopt or terminate an unrelated simulator.

Start RViz in another terminal:

```bash
bash scripts/project.sh rviz
```

RViz runs with simulated time and remains independent of the warehouse owner.
Both commands select `DISPLAY=:2` by default for the container's local noVNC
desktop and default `LIBGL_ALWAYS_SOFTWARE=1`. Set `CSE180_DISPLAY` to select
another configured X display; an explicit `LIBGL_ALWAYS_SOFTWARE` value is
preserved. From Windows, run these commands through the configured Docker
terminal or `docker exec`, as described in [SETUP.md](../SETUP.md).

## Observed validation on 2026-12-02

The [hashed evidence](data/warehouse-lifecycle-20261202.json) pins the three
launcher scripts, 46 raw records, process tokens, signal events and the source
of each result. Successful readiness checks required one Gazebo GUI, one
server and the navigation lifecycle manager's active marker.

| Actual course launch | Observed result |
|---|---|
| `term01` | **GUI setup failed:** inherited `DISPLAY=127.0.0.1:2`; Qt could not connect and GUI exited 134. Owner shutdown later returned 143 with zero survivors. No GUI-startup/cleanup PASS. |
| `term02` | Verified owner TERM; launcher INT, then owned TERM/KILL escalation; final exit 143, zero reported and independently observed owned survivors. |
| `ctrlc01` | Actual tmux pseudo-terminal Ctrl-C; same escalation; final exit 130, zero reported and independently observed owned survivors. |
| `final01` | Fresh ordinary world reached readiness; intentionally left running for subsequent validation. This record makes no shutdown or mission claim for it. |

TERM and Ctrl-C cleanup took **14.510 s** and **14.449 s** from the helper's
first INT to the final-exit file's timestamp. Ctrl-C request to that file was
14.732 s. These intervals use recorded event times and filesystem mtimes.
Both runs required KILL for the Nav2 container. RViz **PID 62317/start token
509455** was verified preserved through both shutdowns and final readiness.
The actual lifecycle driver exited **0**.

All **seven final synthetic OS cases** also passed: normal exits 0 and 7,
orphan child, owner TERM, ignored signals, repeated TERM and actual PTY Ctrl-C.
Each reported zero survivors and preserved an outside sentinel. The initial
repeated-TERM bug remains recorded: a second signal interrupted cleanup,
leaving two fixture processes. The corrected helper ignores repeated INT/TERM
during cleanup. Its executable lines match the tested draft; the adapter's
later display defaults were tested with the actual course launches above.

The helper first asks the launch root to exit with INT, then allows nominal
10 s, 5 s and 2 s polling phases for INT, TERM and KILL. These are phase budgets
with scan/scheduling overhead, **not a strict 17-second wall-clock bound**.
Signals require matching effective UID, PID and start token. The synthetic
token guard did not exercise real kernel PID reuse; its discovery was stubbed.
The separate flock test did not run an actual duplicate simulator launch.
Unobserved fast self-daemonizing children that escape discovery remain outside
the Bash polling guarantee.

Earlier, a separate verified cleanup removed three old orphan Gazebo GUI
clients during motion01. The [motion record](motion-profile-validation.md)
retains that workload intervention and its effect on comparison scope. That
manual historical cleanup is separate from this launcher's ownership behavior.
No latency, recognition, localization-accuracy or mission improvement is
attributed to these lifecycle tests.
