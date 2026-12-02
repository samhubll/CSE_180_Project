# Durable validation-helper source archive

The local static helper archive preserves the temporary calibration, scan-fit,
short-run audit, private E7 variant, corrected E7 recording wrapper and full-v9
capture sources. It also retains their frozen provenance and selected helper
ELFs. **It is neither a full-mission result nor the final submission ZIP.**
Production source remains 7132444e; no build, ROS/Gazebo call, process control or
Git operation was performed by this archive preparation.

- File: `setup-logs/resumed-20261202/cse180-static-713-validation-helpers-v2-20261202.tgz`
- Size: 7,977,450 bytes; SHA-256: `0871a06fd272875265f36bd1816a3a5fa5431795d32c3461ec939a7a2c853af8`.
- 452 regular members: 448 whitelisted source/helper files and 4 metadata files.
  Every decompressed member was read and hashed; all original whitelist hashes
  matched. No duplicate, absolute or parent-traversing paths, symlinks or hardlinks.
- Active world/detector logs, current F1 recordings and fixture ownership ledgers
  were excluded. No model/texture blobs, credentials or build-object caches.

Both the failed pre-motion E7-v1 arming policy and its corrected v2 are retained.
The v1 requested Search-only topics before Search existed; v2 arms the existing
sensor inputs first and preserves the final fourteen-topic nonzero requirement.
The archive is source preservation, not evidence that either diagnostic passed.
The separate closed-recording archive remains unchanged.

Inspect/extract into a NEW review directory, without restoring over active tools:

```bash
archive=setup-logs/resumed-20261202/cse180-static-713-validation-helpers-v2-20261202.tgz
gzip -t "$archive"
tar -tzf "$archive"
mkdir /tmp/NEW_helper_archive_review
tar -xzf "$archive" -C /tmp/NEW_helper_archive_review
```

`archive-metadata/whitelist-manifest.json` maps archive members to their original
paths/hashes. `archive-metadata/FRESH-WORLD-RECIPE.md` gives root's short handoff
for the next full-world startup/RSP evidence. It sets no approval flags. The
current 713 full-v9 draft still requires the NEW world's actual startup, saved
RSP semantics, current loaded plugin/settings, normal physics, restored defaults
and root correspondence review before arming. Existing source/static hashes
cannot establish those live facts.

ROS2 Jazzy, the MRTP overlay, ML environment, pinned upstream xacro and cached
Fuel assets remain documented external dependencies. The source archive retains
historical absolute paths; review/rebase them explicitly for a different machine.
The detailed [receipt](data/static-validation-helper-archive-20261202.json) pins
local payload validation and the separate closed-recording archive. Large local
archives stay ignored by Git; their concise evidence record is reviewable here.
