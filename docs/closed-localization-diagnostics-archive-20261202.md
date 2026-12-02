# Closed localization diagnostics archive

The new ignored archive is 107,574,018 bytes, SHA-256
`bf593b1722e0e482501e8920fd25d77f076db0f58dd97acc8a39c33eca1964ff`:

`setup-logs/resumed-20261202/cse180-closed-localization-diagnostics-20261202.tgz`

All 1,357 regular members passed exact size/SHA-256/member-set checks: 1,351
payload files totaling 521,136,110 bytes plus 6 archive metadata files. A full
gzip read verified CRC/trailer; every original payload was rehashed afterward
and remained unchanged. Before raw hashing and again after writing, 19 exact
saved PID/start tokens were dead, 5 driver PIDs were absent and no selected
inode had a writable descriptor. No SQLite or live ROS/Gazebo API was opened.

The archive contains these actual closed diagnostics under source 6bafff53:
SpinV4/V5, alpha4-optionv1/v2 and stationaryLF→LFP. It also retains their fixed
private operational protocols/verifiers/source/boundedELFs; specific frozen
V5/alpha4v2 source/action/camera/objective packets; and 8 saved actual RSP/physics/
generated-world review files checking 25 fixed course includes. Both frozen
final-review manifests and all 11 declared artifact hashes were reverified.
Long build caches and all world/detector owner directories/logs were excluded.

Failures remain failures. V4 and alpha4v1 retain driver 1/aborted camera 1/native 1.
V5 and alpha4v2 retain clean capture/action exits, but alpha4v2's failed primary
sensor criterion remains false. Alpha4's actual restoration to 0.001 and LFP's
actual restoration to likelihood_field are retained. LFP's four clean exits do
not certify sensor criteria, native accuracy or qualification. Its analysis
was still being finalized when the whitelist was selected and is deliberately
outside this archive; a separate final sealed packet supplies that evidence.

Adjacent manifest/validation/SHA files and embedded `ARCHIVE/` metadata preserve
selection, process closure, outcome snapshots, tool code and every payload hash.
Extract into a separate empty directory; `tmp/` and `MRTP/` member prefixes do
not automatically overwrite original absolute paths. Earlier archives remain
unchanged. This archive changes no production source and establishes no new
qualification, full mission, coverage, final report or submission acceptance.

```bash
cd setup-logs/resumed-20261202
sha256sum -c cse180-closed-localization-diagnostics-20261202.tgz.sha256
gzip -t cse180-closed-localization-diagnostics-20261202.tgz
```

See [the concise JSON receipt](data/closed-localization-diagnostics-archive-20261202.json)
for exact exit/restoration records and frozen-packet hashes.
