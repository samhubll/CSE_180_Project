# Final workspace packaging readiness — 3 December 2026

All six actual source packages and the checked build/configuration resources are present. **The final PDF, final ZIP and its separate extraction build remain pending; no G3 or completion pass is claimed.** This is a read-only source/metadata audit at current source `9df914ef…bdb82`. No build, compression, ROS command or Git operation ran.

| Package | Actual source directory under `/MRTP/CSE180` | Selected regular files | Bytes |
|---|---|---:|---:|
| search | `src/CSE_180_Project/search` | 44 | 542,369 |
| detector | `src/CSE_180_Project/detector` | 10 | 26,197 |
| gotogoal | `src/gotogoal` | 4 | 16,687 |
| patrol | `src/patrol` | 4 | 18,699 |
| safedrive | `src/safedrive` | 4 | 15,401 |
| scout | `src/scout` | 4 | 21,474 |

All 70 source-package files have inventory hashes; there are no source symlinks. The current exclusion policy selects 807 regular workspace files / 42,508,935 uncompressed bytes **before adding this audit's two documents**. This is metadata size, not a predicted ZIP size. Existing ancillary course files and `scout_evidence` are included. The [data inventory](data/package-readiness-20261203.json) records package XML/dependencies, source hashes, selected resources and exclusions.

All 27 checked resources survive exclusions: C++ sources/headers and CMake, stable-goal plugin XML, the unchanged route, calibration manifest, launch/Nav2/RViz/lifecycle configuration, detector Python/setup/config and zero-byte resource marker, environment/setup scripts, report source/map and demo notes. `docs/validation-tools/COLCON_IGNORE` is retained so standalone validation tools do not become extra workspace packages. The robot URDF is generated at build time from the installed, pinned upstream xacro; generated build/install files are regenerable.

The supported existing final command is:

```bash
bash scripts/package-workspace.sh
```

It chooses a new timestamped ZIP and verification directory outside the workspace under `/MRTP/submissions`, discovers all source packages, checks paths/ZIP integrity, extracts separately, clears the original CSE180 prefixes and builds **all six** packages using ROS Jazzy, external MRTP and the ML environment. It refuses existing output/extraction paths. `--no-extracted-build` records an incomplete build and returns nonzero; it cannot finish G3. No invocation or artifact was produced here. Historical source preflights and the UNFINISHED checkpoint ZIP are separate evidence and do not establish the final current-source archive.

External dependencies intentionally remain outside this ZIP:

- ROS Jazzy/Nav2/Gazebo and `/MRTP/MRTP/install/setup.bash`, including course `navigation`/`gazeboenvs`; installed TB4 description/simulation, warehouse world and map. All named local entry paths currently exist. The external world references nine unique Fuel asset URIs. Package runtime still needs those assets or their reproducible Fuel retrieval.
- `/opt/cse180-project-venv` and `/opt/cse180-models/yolov8n.pt`. `scripts/setup-detector.sh` recreates pinned CPU Torch2.7.1/torchvision0.22.1 and requirements (`ultralytics8.3.228`, NumPy1.26.4, OpenCV4.11.0.86, cffi1.17.1), then fetches the named model. Preserve the measured model identity; cached weights are excluded.
- The calibrated description checks 13 upstream xacro hashes; all 13 currently match the manifest. Preserve that reviewed ROS/course environment rather than treating a changed upstream description as equivalent.
- ZIP/Ruby/timeout/SHA tools and LaTeX/pdfinfo/pdftoppm are present. External libraries/tools used by offline validation remain separate build dependencies.

For manual project commands after relocating the extraction, set `CSE180_MRTP_SETUP=/MRTP/MRTP/install/setup.bash`; `scripts/ros-env.bash` otherwise expects MRTP as a sibling workspace. The packaging script's extraction build already sources its explicit external MRTP path.

The documented ZIP exclusions remove build/install/log trees, Git metadata, caches/venvs, every `setup-logs` directory, model blobs/`models`, credentials and node_modules. No current required core source/configuration lives inside an excluded model directory. Source symlinks outside the workspace are rejected; staging a symlink to `/tmp` is not a solution.

There is a separate **validation-reproduction gap**. The core six-package build inputs are present, but `/tmp` packets and ignored `setup-logs` archives do not enter this ZIP. Stage selected source-only proof packets as ordinary files beneath an ignored-by-colcon documentation directory, with original hashes/provenance and explicit path-rebasing/build instructions:

- Current D4 snapshot/private delta/CMake/identity policy and the new retained-stop53 wrapper/bindings/tests.
- The explicit cap10 C++ ROI replay/build recipe, source-time TF/raw-CDR decoder and current closed-audit adapters, including the actual E6 null-handling correction and admission/scoring scripts.
- Current full-v15 capture/closure/protocol helpers and the current positive-fault wrapper/context recipes used by cited results. Preserve historical failures and version distinctions.
- The CameraV5 standalone build recipe. Its **exact measured source is already included** as `docs/validation-tools/source_image_capture_v5.cpp`; the older `source_image_capture.cpp` is a different recorded revision. Current NativeV2 and HistoryV2 source hashes also match the closed E6 collector receipts. Their source, CDR parser and generic fault helpers are already present.

Raw bags/images, model/Fuel blobs, installed binaries and object caches are not needed to build the core workspace and remain outside normal source commits. Keep their separate evidence-archive locations/hashes; an ignored validation archive is not the final whole-workspace ZIP. Copy only reviewed helper sources/protocols, not active logs or ownership ledgers. Existing absolute-path records retain their original provenance; document rebased copies rather than silently relabeling them portable.

Remaining concrete inputs/checks:

1. Actual current-source full-run mission/default-world score/environment/coverage inputs for the report; then `scripts/render-report.sh` must create `docs/report.pdf` and provenance. Rendered pages need visual inspection for readable, unclipped content and at most two pages. The PDF is currently absent. The ZIP path guard accepts any project PDF, so it does not replace final-report/G2 checks or authorize a draft/placeholder.
2. Source-only durable staging and reproducible recipes for the selected temporary proof packets above, if the submission is expected to reproduce those cited validations.
3. Actual final ZIP creation, expected paths/integrity/hash receipts and a successful all-six-package build from the separate final extraction. Record actual outputs in `.verification/packaging.json`.
4. Final current-source acceptance evaluation with every required remaining observation/check honestly resolved. This audit changes no acceptance evidence and supplies no G3 pass.

The later [source reproduction capsule](validation-tools/reproduction-20261203/README.md) now stages the selected v16 capture/decoder, cap10 replay, D4/E6/E7 helpers and collector build recipes as ordinary source files. Original hashes and path-rebasing notes are retained. Its hash/syntax checks passed; the new standalone CMake recipes remain unbuilt, and final report/ZIP/extraction/G3 checks are still pending.
