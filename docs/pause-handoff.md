# Paused at the user's request

**Latest pause: December 1, 2026, 20:59 UTC.** Read
[the current checkpoint](pause-handoff-20261201-2059.md) first. The older record
below is historical and its queued runners must not be resumed.

Resumed December 1, 2026 at 10:02 UTC. This file retains the historical pause
checkpoint. See `implementation-progress.md` and subsequent acceptance evidence
for the resumed work; do not restart old queued scripts.

Paused December 1, 2026, 09:10 UTC. Resume by reading `CODEX_FINISH.md`,
`AGENTS.md`, and this record. **The final project is not accepted or complete.**

## Safe stopped state

All queued mission/check/rebuild runners and the project detector were stopped.
No search, Navigator worker, detector, compiler or colcon process remained in
the final process audit. Fresh `/odom` at simulated time 5988.132 s reported
zero linear and angular velocity. Gazebo acknowledged `pause:true`. The
independent action-status subscriptions timed out; do not describe those as
verified no-active-goal checks. The last actual smoke result reported successful
cancellation cleanup and stopped motion.

Gazebo, Nav2, separate RViz and the Xvfb/noVNC desktop remain open; physics is
paused. No person/obstacle fixture is intentionally left added. The ordinary
person helper was actually spawned and removed successfully earlier; the new
temporary-obstacle helper has only synthetic tests so far. Recheck native
fixtures and goal status before another mission.

Raw pause evidence: `setup-logs/final/pause-state.json`, `pause-odom.yaml` and
`pause-world-control.reply`. No queued runner should be restarted blindly.

## Current implementation and observed results

- Search remains C++; source-time perception, depth matching and confirmation
  are preserved. Controller fixes now buffer laser scans for bounded exact-time
  TF retries and enforce an explicit, person-count-independent completion guard.
- Mission tests: 19 standalone cases pass after those fixes; syntax, cppcheck
  and style passed. Coverage tests: 12 pass. A fresh final installed-package
  test run after all latest changes is still required.
- The last complete scoped run before those final fixes reported search 101
  checks with zero failures, detector three checks with one existing skip and
  zero failures. The latest interrupted build is **not** passing build evidence.
- `smoke-navigation5` failed safely at 4/16 views due to stale scan/map quality.
  It did not return home. Retained result:
  `/MRTP/CSE180/setup-logs/final/smoke-navigation5.json`; copied raw evidence:
  `setup-logs/final/smoke-navigation5-raw/`. The subsequent scan-retry correction
  is not live-validated yet. No smoke6 or full mission has run.
- Its independent motion probe passed: 261 distinct processed images,
  1.962249 simulated-source Hz; median/p95/max latency 0.303/0.357/0.648 s.
  It saw empty arrays, so this does not prove positive-person map accuracy.
- Source identity at pause:
  `e3301be1aad911b1402ac4fee6e80d70f5ca10bbd4ad15deabb157fe5404be64`.
  Recompute it; the installed binary may be stale after the interrupted build.

## Coverage checkpoint and partially reconciled files

The frozen C++ route has 72 stops / 576 views, 1440 simulated seconds minimum
settling/dwell before travel/turns. Its first two stops are unchanged from the
last smoke. Near-range assumptions remain measured radial 2.7–8 m plus optical
depth at least 2.611 m, not the sensor clipping interval.

Native nominal coverage is unchanged from 70 stops: 1,418,780/1,422,292 free
cells visible, all 1,156,916 safe cells visible, 3.1608 m² boundary gaps. Every
coarse safe target has one fixed viewpoint/heading visible under all 27 tested
individual pose/yaw perturbations. These finite checks do not prove universal
coverage or recognition. The adjusted pocket viewpoint has a 0.03 m gate and
a documented whole-disk clearance bound; actual navigation precision is untested.

Metrics, SVG, waypoint CSVs, sensitivity and numerical proof assets are updated.
**Partial work preserved:** `docs/coverage-plan.md` still describes 70 stops and
old pose losses; `coverage-plan.png` has not been rerendered for 72; comparison,
refinement and validation metadata need reconciliation. `docs/coverage-tools/`
contains offline reproducers and historical fixture headers, but its commands/
README and the pocket/west certificate integration require review. Do not
publish these partial descriptions as final coverage evidence.

## Environment and restart

Regenerable build/install caches were copied to Linux storage to avoid slow
Windows/9p I/O; logical workspace paths remain unchanged:

```text
/MRTP/CSE180/build   -> /tmp/cse180-build-cache-dec01
/MRTP/CSE180/install -> /tmp/cse180-install-cache-dec01
```

Original cache backups remain outside the workspace at
`/MRTP/CSE180-build-cache-backup-dec01` and
`/MRTP/CSE180-install-cache-backup-dec01`. If `/tmp` is lost, regenerate the
caches or deliberately restore those backups before rebuilding. The separate
extracted-workspace build remains required; these caches prove no portability.

From the repository, resume with deliberate fresh commands:

```bash
source scripts/ros-env.bash
gz service -s /world/warehouse/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause:false'
bash scripts/project.sh build
# Run fresh scoped search/detector checks, then one new two-stop smoke:
bash scripts/project.sh smoke /tmp/cse180-validation/resume-smoke-01/result.json \
  -p smoke_waypoints:=2
```

The wrapper can restart the detector with the verified 0.5 confidence, one CPU
thread, inference size 640 and 2 simulated Hz cap. Use a new absolute evidence
path for each run, copy completed raw directories back to ignored setup logs,
and keep failed results. Expect exactly 16 valid smoke views, actual recorded-
home return within 0.25 m / 0.10 rad, successful home action and stopped cleanup
before starting full missions. Recheck actual model path/hash and live contract.

Then finish default-world full search, scored ordinary/partial/weak placements,
second legitimate start, failure/obstacle/close-pair cases, executed-view coverage,
actual two-page PDF and visual inspection, whole-workspace ZIP/extracted build,
and `bash scripts/acceptance.sh --full`. The initial evaluate-only matrix correctly
returned nonzero with all 34 required gates pending. No actual final PDF, ZIP,
full default score or successful home-return evidence exists yet. Keep roadmap
acceptance boxes unchecked until observed. Commit and push logical units as
authorized; do not upload to the course system.
