# Closed validation evidence archives

Two local validation archives completed with actual exit **0**. Each is
`setup-logs/evidence-archives/<directory>/archive.tar.gz`:

| Directory | Bytes | SHA256 |
| --- | ---: | --- |
| `cse180-depth10-positive-two-shorts-20261203` | 1,195,692,022 | `b6da41a254d9909949bfa73832f0079e84c8fcc447d6c3718f5e8ca691d0525d` |
| `cse180-a956-first-full-failed-20261203` | 1,373,605,383 | `eb4903495ad565eb5aaac8cd947c4bc392c8fd09fb6a2b2ea35b1a3ff4353bb4` |

The current9df archive contains both qualified16-view/home short runs. Their
original default-full scorer failures remain. The historical a956 archive
preserves the cancelled47/592-view attempt, its two background-depth extras and
nonzero outcomes. Archive integrity does not make those experiments successful.
The [live validation](depth10-live-validation-20261203.md) and
[first full-attempt record](full-attempt01-background-depth-20261203.md) retain
experiment scope and failures.

Actual `gzip -t` returned0 for both. All2,191/727 member names, byte sizes and
SHA256 values matched the selected sources. Before/after checks verified frozen
closed guards, exact owner PID/start retirement, zero outer-owner survivors and
no writable selected-evidence descriptors. All canonical compressed raw bags,
source PPMs, native poses and original receipts are included, alongside decoded
depth, reports and frozen offline helpers. No SQL was opened by archival.

Only duplicated `conversion/input-copy/**` and regenerable
`conversion/uncompressed/**` were omitted: **16files/9,406,733,359bytes** for the
shorts and **17files/11,546,166,660bytes** for the failed full attempt. Original
conversion logs, manifests, YAML and exit receipts remain. Each archive directory
has an exact `exclusions.json`, `result.json`, `member-verification.json`, source
manifest, closure receipts and regeneration README. Their paths/hashes are pinned
in the [data record](data/depth10-evidence-archives-20261203.json).

To regenerate omitted analysis, restore archived original paths only inside a
separate disposable ROS Jazzy environment with the documented project/MRTP
setup. Source the documented environment, then run the frozen offline adapter
with a NEW output directory (these commands were **not** run during archival):

```bash
bash /tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/run-closed.sh /tmp/cse180-validation/20261203-depth10-live-regression-01 /tmp/NEW_REGENERATED_depth10_trial01
bash /tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/run-closed.sh /tmp/cse180-validation/20261203-depth10-cropped-point-02 /tmp/NEW_REGENERATED_depth10_trial02
bash /tmp/cse180-full-default74-cancelled-closed-audit-a956-20261203/run-closed.sh /tmp/cse180-validation/20261203-full-default74-independent-a956-01 /tmp/NEW_REGENERATED_a956_full_attempt01
```

The adapters check closure before copying canonical compressed input and offline
conversion. Keep original reports and pins intact; regenerated SQLite hashes can
differ across dependency versions. Olda956 capture source/ELF pins stay
historical; they are not asserted equal to current9df production bytes.

These ignored **validation archives are not the final whole-workspace ZIP** and
provide no G3 or project-completion pass. Raw archives remain local and are not
pushed to Git; only this concise metadata record is tracked. No active BASIC,
world or detector files were copied, and no simulation/build/Git action occurred.
