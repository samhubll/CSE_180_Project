# Closed LFP short-trial archive

The new ignored archive is **190,991,691 bytes**, SHA-256
`14c4b2cae5b30d50caad2654b125d923f3b87bb78c8870dde180ccb61a7f9f53`:

`setup-logs/resumed-20261202/cse180-closed-lfp-shorts-20261202.tgz`

All 2,320 regular members passed exact size,
SHA-256 and member-set checks: 2,313 payload files
(740,652,553 bytes) plus 7 archive
metadata files. A full gzip read checked its CRC/trailer. Every original payload
was rehashed afterward and remained unchanged. Before raw hashing and again
after archiving, 21 saved PID/start tokens
were dead, 10 bare PIDs were absent and no
selected inode had a writable descriptor. No SQLite or live ROS/Gazebo API was
opened; no process control, production edit, build or Git action was performed.

The archive preserves both closed source-8a two-stop trials and raw bags, RGB,
Native, source history, mission/action/parameter receipts, frozen offline audits,
trial-01 motion scores, trial-02 sensor-objective seal and subsequent Native
postscore. All four final manifests and 31 declared artifact hashes were also
rechecked; that supplementary receipt is outside the archive and pinned in the
public JSON. The immutable 8a installed snapshot, all 73 parent source inputs,
actual 8a build receipt and historical full-recipe preparation are included.
That full recipe remains DRAFT with false approvals; it was not executed.
Current installed outputs and the independently building next candidate are
excluded. The combined public short-run brief was still being written and is
also excluded; its underlying frozen evidence is included.

Both trials completed 16 views/home with all six capture/driver exits zero.
Trial 01 passed its declared short checks: maximum credited Native XY error
0.097425 m. Trial 02 **failed** the unchanged 0.25 m guard: maximum 0.330539 m.
The parent repeat exited 1, so only **1 of 2** required repetitions qualifies.
Both source histories retain `pass:true`, `all_inputs_available:false` and no
positive box-header witness. Zero exits do not override the failure or establish
positive-person, full-mission, E7, coverage or final-submission acceptance.

Old world/detector logs were included only after requested TERM shutdown,
world final exit 143, zero survivors and exact token closure. Earlier archives
remain untouched. Adjacent manifest, validation and SHA files, plus embedded
`ARCHIVE/` metadata, preserve the selection, closure proof and payload hashes.
Extract into a separate empty directory; `tmp/` and `MRTP/` prefixes do not
restore original absolute paths automatically. This is an evidence archive,
not the final workspace submission.

```bash
cd setup-logs/resumed-20261202
sha256sum -c cse180-closed-lfp-shorts-20261202.tgz.sha256
gzip -t cse180-closed-lfp-shorts-20261202.tgz
```

See [the JSON receipt](data/closed-lfp-short-archive-20261202.json) for exact
outcomes, history flags, archive hashes and verification receipts.
