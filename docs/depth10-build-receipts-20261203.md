# Current depth10 build and scoped-check receipts

Source identity `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`
retains the focused10m localization-depth default and C++ regression inb07e910.
Documentation/GUI-evidence commits afterward have not changed that identity.

The prescribed `bash scripts/project.sh build` actually exited0 at09:54UTC.
Actual selected-package testing at09:55 exited0:

- Search:218tests,0errors,0failures,0skips.
- Detector:3tests,0errors,0failures,1existing skip.

Original commands/logs/exits remain in
`/tmp/cse180-depth-cap-comparison-20261203/`. A separate receipt view at
`/tmp/cse180-depth10-current-build-receipt-view-20261203/` copies the build and
test logs byte-for-byte and names the original exit files in `derivation.json`.
It does **not** claim another build or test execution. New read-only environment,
installed-resource/model/dependency checks and scoped `colcon test-result`
readers actually ran at10:15–10:16UTC; each exited0. The combined XML result is
221cases,0failures,0errors and1explicit skip. No missing old acceptance-driver
exit was invented.

Current A1/A2/A3/B1/C1/C2/C3 evidence binds those actual same-source commands.
Together with the separately [observed GUI](depth10-gui-observation-20261203.md),
the interim command

```bash
bash scripts/acceptance.sh --full --evaluate-only \
  --output-dir /tmp/cse180-depth10-current-build-receipt-view-20261203/acceptance-after-build-gui
```

actually exited1: **8/34PASS;26required gates not passed; OVERALL INCOMPLETE**.
The machine-readable matrix is `acceptance.json` in that output directory.
Historical a956fault records do not become current9df PASS. Current live short
runs still need their independent audits; full scenarios, coverage, remaining
faults, final report, final ZIP and the fresh conjunctive `--full` run remain
required. This receipt update is not the final acceptance test.
