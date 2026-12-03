# Current validation source capsule

This source-only capsule preserves selected current validation programs and their original hashes. It adds portable CMake recipes for the existing exact collector/ROI sources. No runtime approval, detector result, full mission, coverage or G3 pass follows from staging these files.

The production parent is `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`; the private D4 source identity is `d4bbdd25ca1e8bac5ec983eccc5ee32079d4828b4faa554fa9d6c8aed5b55e80`. Production files and existing pinned helper sources were not changed. `source-inventory.json` maps every preserved file to its original absolute path, size and SHA256.

Included sources:

- `capture-v16`: the frozen normal 74-stop/592-view capture programs, binder, unapproved examples, regression checks and v15 failure lineage. Original manifest SHA: `63d7c8d0a5f54121d528bfef30419b07b192228a6d358f352b119feea08f7f69`.
- `closed-full-v16`: strict plan/source/hash/owner/FD closure and raw decoding, source-time TF, actual-admission, Native and scoring analysis. Original manifest SHA: `8f26de4f7cf1f42c3a10614d157adc9502f3e55d79159122ac48be9b8384bea4`.
- `roi-cap10`: the exact existing C++ central-ROI/projection replay with explicit 10m maximum, plus a new source-pinned portable build recipe. No generic 100m tool is substituted.
- `d4-original`: the exact private delta, CMake, source/identity manifests and policy test source. The 17 parent compile files are reconstructed from the existing verified repository rather than duplicating old source trees. `materialize-d4.py` checks all 73 parent identity files, applies the zero-fuzz delta and checks all 23 D4 inputs/source identity; it copies no ELF and builds nothing.
- `e6-closed-original`: the actual local null-safe adapter correction, source-admission/Native/all-four scorer review programs and original diffs/provenance. `e7-stop53-original`: the one-female retained-stop53 wrapper, false/unset review example and pure guards. `fixtures-original`, `geometry-original` and `support-original` contain the selected exact source/helper declarations these programs reference.
- `collectors`: a new portable CMake for NativeV2, exact CameraV5, HistoryV2 and stopped odometry. It uses the existing CPP sources in the enclosing repository; source hashes must match. The older `source_image_capture.cpp` is intentionally not substituted for measured `source_image_capture_v5.cpp`.

No raw bags, depth/RGB payloads, images, models, Fuel assets, installed ELFs, object libraries, active ownership ledgers or external symlinks are included. Original manifests may reference those external artifacts; their original records remain unchanged. The ignored evidence archives are separate data/provenance deliverables, not part of this source capsule. `COLCON_IGNORE` and the parent ignore marker keep these tools out of the six-package workspace build.

## Safe verification and future builds

Run only the source/hash verifier during an active simulation:

```bash
python3 docs/validation-tools/reproduction-20261203/verify-capsule.py
python3 docs/validation-tools/reproduction-20261203/materialize-d4.py "$PWD" --verify-only
```

After the full mission is closed, these are build recipes in NEW external directories, not commands executed by this staging unit:

```bash
source /opt/ros/jazzy/setup.bash
source "${CSE180_MRTP_SETUP:-/MRTP/MRTP/install/setup.bash}"
cmake -S docs/validation-tools/reproduction-20261203/collectors -B /tmp/NEW_validation_collectors -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/NEW_validation_collectors --parallel 1
cmake -S docs/validation-tools/reproduction-20261203/roi-cap10 -B /tmp/NEW_roi_cap10 -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/NEW_roi_cap10 --parallel 1
```

Both CMake recipes locate this extracted repository relative to their source directory; `-DCSE180_REPRO_PROJECT_ROOT=/ABSOLUTE/CSE_180_Project` overrides it. They fail on source hash changes. Dependencies remain ROS2 Jazzy, nlohmann_json, OpenSSL and the Gazebo transport/messages packages; the normal ROS/course overlay supplies them. These new recipes have only source/syntax/hash review here, **no configure/build result**. A rebuild may have different ELF bytes due to paths/toolchain. Record its actual hashes and use a NEW reviewed protocol; do not substitute it into a historical or currently running frozen capture.

D4 text inputs can be reconstructed without compiling:

```bash
python3 docs/validation-tools/reproduction-20261203/materialize-d4.py "$PWD" /tmp/NEW_D4_source_only
```

The preserved original D4 CMake requires a separately supplied, verified adjacent Navigator worker. Its recorded installed-worker hash is `bb3991e2ac6c752012aaeafc16fc88fbb2dc4aff7432bf173307f82b94108d04`; no binary is bundled. A differently rebuilt worker requires an explicitly new build/provenance binding and private identity review. Source reconstruction is not permission to run it or evidence of identical ELF behavior.

## Absolute paths and closed-data analysis

The original capture/wrapper/analyzer sources deliberately retain their original absolute paths and hash-bound records. **They are not portable launch entrypoints as copied. Do not execute them unchanged.** Read [REBASING.md](REBASING.md), use a NEW review/build/analysis directory, and keep the original copies intact. No current world or active capture is selected by this capsule.

Before any saved-bag copy, decompression or SQL, establish real whole-owner closure: driver/job/collector receipts agree; exact owner/session/discovered-descendant PID/start tokens are retired; survivor counts are zero; and selected canonical files have no writable FDs. Only then hash/copy the original FILE-zstd chunks, convert offline, verify derivative closure/integrity and decode. Preserve failed/cancelled results, original partial/false History flags, transport warnings and scorer nonzero exits. Offline candidates never count as actual Search admissions. Root must perform any future ROS/fixture/motion work in Gazebo with simulated time and fresh explicit source/world/fixture review.

The v16 fix changes only both depth10 reads to Search's actual `.mission.log`; the 30wall budget and all predicates remain. D4 changes only its acknowledged private long-view policy; the production route remains unchanged. E6 merging limitations and E7 global coverage gaps remain distinct. This source staging does not complete the report, final ZIP/extraction build, global E7 or final acceptance.
