# One-hour checkpoint: usable perception, autonomous mission incomplete

Requested window:2026-12-02 12:28:44–13:28:44UTC. Final evidence/commit sealing
continued slightly beyond that window. No final project completion is claimed.

Observed results:

- Current source`d7a069b7a8c2c703fc39720d019685d9112e17e747b225e27687180854cbdd2b`
  passed the prescribed build and184 search checks; detector had no failures
  and one existing skip. Corrective navigation now has its own bounded allowance
  within heading feedback, with an independent hard overall deadline.
- The single12m AMCL candidate failed0/16 on localization recovery. It stopped
  and restored all seven parameters. A second trial was not run. The profile
  remains exploratory; no additional tuning sweep was performed during the hour.
- The real side-on fixture missed0/10. The frontal sample recognized and
  localized10/10, approximately0.096m XY error, exact depth timestamp matches,
  strong central-ROI support and stableID0. The[perception evidence](hour-perception-check.md)
  preserves source-probe failures and startup raw-data limitations separately.
- Root observed the actual RViz map/localization/green marker and Gazebo motion.
  Two additional collision-checked MRTP turns returned success; independent
  native capture measured0.494725rad yaw span,1322samples and21ms maximum gap.
  Actual screenshots are[confirmed marker](assets/hour-demo-confirmed.png)
  and[turn sequence frame](assets/hour-demo-turn.png). This is a separate GUI
  demonstration, not autonomous search or return-home acceptance.
- A complete six-source-package **UNFINISHED checkpoint ZIP** passed integrity
  and all569 archived source hashes. All six packages built successfully from
  a separate extraction in21m32s, with source identity unchanged, declared
  ROS/MRTP dependencies and no original CSE build paths.

ZIP:
`/MRTP/CSE180-checkpoints/20261202-hour-d7a069b7-UNFINISHED/CSE180-UNFINISHED-source-checkpoint.zip`

SHA256:`823fe5b570d4736e52b5ee46fd503d1393835e2adec7a9bfde740d66d03b21cf`.
[Tracked extracted-build verification](data/workspace-checkpoint-build.json)
and the archive's`UNFINISHED-CHECKPOINT.md` explicitly exclude final PDF/G3
acceptance. The ZIP is a frozen source checkpoint, not a submission archive.

The actual full acceptance command rebuilt/tested current source; automated
checks passed. The final evidence-only reevaluation, after the observed G4
record, still exited1: **8/34 passed,26 required gates not passed**. Raw output:
`/tmp/cse180-validation/20261202-hour-closeout/acceptance-final/acceptance.json`.
No missing, stale or failed gate was bypassed.

Temporary people were removed through their exact owned private ledgers, with
native verification and default-person protection. Gazebo and the passive
detector remain running. All controlled actions are terminal; the demonstration
Search process was stopped. No physical robot or remote deployment was used.
Completed source/documentation/evidence units were committed and pushed to
`origin/main`; raw logs, weights, build files and generated ZIP remain outside Git.

The next task is **localization**, not starting a long full mission immediately.
The local scan-health score can accept an inaccurate map pose, while bounded
no-motion recovery can fail to leave that mode. First establish two consecutive
16-view/actual-home runs with independent pose checks. Then run the full default
and combined unknown-person/second-start scenarios, unresolved fault/coverage
checks, actual final PDF and final whole-workspace submission/extraction checks.
Full missions remain0/2; milestones4–6 remain incomplete. The earlier12–18hour
estimate is unreliable until the localization blocker is resolved.
