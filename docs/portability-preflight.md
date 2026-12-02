# Provisional isolated source-build preflight

The **old `02d1e0fd847575a52a67c44b70fc65f7e8df1d12f1ada836c674cd1b37e546a6`
source snapshot** builds in an isolated workspace. This is **not ZIP,
extraction, report or G3 acceptance**, and does not validate later production
changes. The [compact record](data/portability-preflight-20261202.json)
preserves source identity, exact package inventory, command/environment records,
reported timings and SHA256 hashes of raw commands, logs and audits.

The copy froze at **2026-12-01 23:37:40 UTC** under
`/tmp/cse180-portability-preflight-20261201-Mpq1iY/CSE180`:
**367 files /22,853,274 bytes**, without original build/install/log trees,
Git metadata, caches, credentials or model weights. Before/after-original and
copied source identities matched. There were no source symlinks requiring
relocation. The actual six packages are **detector, gotogoal, patrol,
safedrive, scout and search**; their package XML hashes are retained.

## Observed commands and results

Both phases clear original CSE180 prefixes and use the documented external
`/MRTP/MRTP/install/setup.bash` and `/opt/cse180-project-venv`. Builds run at
nice 15 with sequential colcon, `MAKEFLAGS=-j1` and
`CMAKE_BUILD_PARALLEL_LEVEL=1` so live simulation can continue separately.

| Phase | Command in the isolated copy | Observed result |
| --- | --- | --- |
| Project packages | `bash scripts/project.sh build` | Exit **0**, 2 packages, **21min 22s** |
| All six packages | `python3 -m colcon build --executor sequential --event-handlers console_direct+` | Exit **0**, 6 packages, **13min 3s** |

The first phase builds fresh project targets from the copied sources. The
second phase clears prefixes again and uses the packaging workflow's inner
colcon-build command with sequential resource limits. It reuses only the
same isolated copy's newly built search/detector artifacts; it is not a
second clean build of those two packages. No original CSE180 overlay is
sourced in either phase. Original production, build and install files were
not changed, and no ROS/Gazebo nodes or Git commands ran in this preflight.

After both builds the copied identity is unchanged, and that identity occurs
in the installed search executable. All **22** generated search compile
commands have **zero** original `/MRTP/CSE180/` or previous task-cache prefixes.
External ROS/MRTP dependencies remain explicit rather than being bundled or
substituted. These checks concern source/build relocation, not runtime
behavior.

## Raw evidence and remaining acceptance

The directory above retains `inventory-copy.rb`, `copied-files.json`,
`copy.json`, `build-preflight.sh`, both environment snapshots,
`project-build.log`, `all-six-build.log`, exit files, the exact six-package
list, `preflight.json` and `compile-prefix-audit.json`. Their hashes are in
the compact record. The runner records the complete prefix clearing and
source commands, not just the abbreviated commands in the table.

`scripts/package-workspace.sh` has no reusable extraction/build subroutine;
its real-PDF and final-artifact requirements were not bypassed. No placeholder
PDF or archive was created. **The actual final ZIP must still be produced,
inspected, extracted and built from its current source contents, with the
required report and final acceptance evidence.** This preflight cannot issue
G3, report, mission or overall-project PASS.
