# Closed positive-fault evidence archive — December 3, 2026

The local ignored archive completed with actual exit **0**:
`setup-logs/evidence-archives/cse180-depth10-positive-faults-20261203/archive.tar.gz`.
It is **911,313,799 bytes**, SHA256
`a6f9365e518830c10708e0e5233d0808c70f9cc1ca79b74e0443080800ec0b12`. The [data receipt](data/depth10-positive-faults-archive-20261203.json)
pins the inventory, integrity checks, source hashes and closure receipts.

| Closed evidence | Original owner exit | Outcome retained |
|---|---:|---|
| F4 retry02 |0 |Declared historical-TF checks and normal recovery passed |
| F6 epoch01 |0 |Declared positive epoch/reset checks and normal recovery passed |
| F3 retry02 |1 |Expected main fault failed safely; normal recovery failed2/8/nohome |

These are historical source9df results. Archive integrity does not change the
[F3 recovery failure](depth10-depth-recovery-failure-20261203.md), the earlier
startup failures or any source-history/secondary-stop false and partial flags.
The [F4](depth10-positive-historical-tf-validation-20261203.md) and
[F6](depth10-positive-epoch-validation-20261203.md) records retain their own
bounded acceptance scopes. This is not the final whole-workspace ZIP, G3,
full-mission, E7 or complete-coverage evidence.

All **1,144 selected files /2,332,586,391 source bytes**
were retained, including all three complete canonical run trees, 6 raw SQLite
bags containing recorded CDR, metadata, source PPMs, native poses, process/exit
receipts and exact closed diagnostics. Static parent packets were selected only
through their explicit frozen file/dependency manifests. Both distinct offline
geometry/TF-helper versions needed by F4/F6 are included. The F3 relay C++/CMake,
helper regression and actual tool binaries are retained. Earlier F4 startup
context contains only the exact metadata/absence receipts used by its finalizer.
**No selected evidence was omitted**; even the small duplicated F6 assessor
input copy remains. Active Stage02, live world/detector files and mutable global
fixture ledgers were never selected or copied.

Before copying and after verification, all saved exact PID/start tokens and
owner/session tokens were retired, owners had zero survivors and selected-file
writable-descriptor checks passed. Every original selected source was rehashed
at the end with unchanged names, types, byte counts and hashes. Actual `gzip -t`
returned **0**. All **1,150 member names/types/bytes/SHA256 values**
matched, with no missing, duplicate or unexpected members. Creation used fast
gzip1 at nice19; archival Python and gzip were restricted to one CPU, with the
actual resource receipt retained. No SQL query, ROS/simulator call, build or Git
action was performed by this archive operation.

Reproduce the integrity checks without extracting over active paths:

```bash
cd setup-logs/evidence-archives/cse180-depth10-positive-faults-20261203
sha256sum -c archive.sha256
gzip -t archive.tar.gz
# Inspect source-manifest.json and member-verification.json for exact members.
```

Actual `gzip -t` was performed during archival, and the SHA256 receipt records
the actual archive hash. A new archival invocation requires a new
output directory; the creation script and reused prior helper are pinned in
the data receipt. Restore original paths only into a separate disposable ROS2
Jazzy environment. Frozen offline review scripts depend on the recorded path
layout, Ruby JSON/YAML/Fiddle/libsqlite3 and Python YAML/Pillow; they require NEW
output paths/copies because their original outputs and public docs are exclusive
writes. The archive README identifies the exact F3/F4/F6 helper entry points.
Do not run archived live fault launchers to reproduce an offline analysis.

The raw archive and durable verification sidecars stay ignored by Git; this
public receipt contains concise hashes rather than raw recordings.
