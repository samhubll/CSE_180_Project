# Durable closed 55/R20 qualification evidence

The new ignored archive preserves both actual closed trial01 recordings and
frozen supporting tools. It is **151,537,642 bytes**, SHA-256
`093e59ca4e41e651fb79b5e23389193114c015c429536793061e4526b99c8350`:

`setup-logs/resumed-20261202/cse180-closed-55-r20-qualifications-and-tools-20261202.tgz`

All 1,830 regular members were verified: 1,824 selected payload files totaling
640,194,640 bytes, plus 6 archive metadata files. Verification streamed every
member and checked its exact byte count/SHA-256, exact member set and safe
relative path; a separate full gzip read verified its CRC/trailer. Every
original selected file was rehashed afterward and remained unchanged.

Before hashing raw payloads and again after archiving, the guard checked 13
saved PID/start-token pairs, 11 saved PID absences and every selected inode for
writable descriptors; none remained open for writing. No SQLite, ROS/Gazebo,
robot control, original workspace build or Git mutation was used. Current
production identity remained 6bafff53. Existing archives were preserved.

The archive includes closed 55 and R20 trial01 raw bags/images/native/history/
mission results; fixed commands and build receipts; frozen CameraV5 source,
ELF, pure checks and stationary audit records; both causal/objective packets,
AMCL primary source review and closed failed Spin prearms v1–v3 with the sealed V3
cloud analysis. World/detector owner directories/logs and active Spin V4/V5
recordings were excluded. The separate stationary V5 raw 66-image capture is not
included. The final public particle-support brief arrived after inventory;
its underlying sealed tools/results are included, while that brief remains in
the repository. Cross-references outside the whitelist may need earlier
archives or repository sources.

This preserves adverse results. 55 internally completed 16 views but failed
independent native/camera qualification. R20 failed 0/16; its source-history
capture remains partial and its missing exit receipt remains missing. Failed
prearms do not prove a completed spin. This archive adds no qualification,
recognition, full-mission, coverage or final-submission PASS.

Adjacent `.manifest.json`, `.validation.json` and `.sha256` files retain the
payload inventory and verification result. The archive's `ARCHIVE/` members
also contain the exact creation/audit script, selection, closure-before proof,
payload hashes, outcome snapshot and restoration notes. Extract to a separate
empty directory; its `tmp/` and `MRTP/` prefixes do not automatically overwrite
original absolute paths.

For an independent integrity recheck:

```bash
cd setup-logs/resumed-20261202
sha256sum -c cse180-closed-55-r20-qualifications-and-tools-20261202.tgz.sha256
gzip -t cse180-closed-55-r20-qualifications-and-tools-20261202.tgz
tar -tzf cse180-closed-55-r20-qualifications-and-tools-20261202.tgz
```

Concise machine-readable observations are in
[data/closed-qualification-archive-20261202.json](data/closed-qualification-archive-20261202.json).
