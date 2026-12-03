# Depth10 live validation — December 3, 2026

Two short current-source missions passed their declared smoke checks, including actual source admissions, home return, stopped odometry and seven-value controller restoration. This is **not full-mission acceptance**. Source: `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`; the change limits Search depth samples to **0.3–10 m**. The detector profile remains YOLOv8n, confidence 0.5, requested size 640, one CPU thread, configured 2 Hz cap; Search confidence remains 0.5. No new detector-range sweep was performed.

The continuing Gazebo world was started under parent `a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`; its Nav2/localization/robot description were unchanged. Search/detector owners and live parameter snapshots identify 9df. These runs do not turn historical parent fault results into current-source acceptance. All robot movement occurred in Gazebo with simulated time. Existing route coordinates were used without person-derived goals.

## Actual short-run results

| Measurement | Trial01 | Trial02 |
|---|---:|---:|
| Existing zero-based route indices | 5,6 | 4,5 |
| Completed views | 16/16 | 16/16 |
| Mission duration, wall/sim seconds | 454.307143/342.204 | 450.652923/338.163 |
| Map return XY/yaw error, m/rad | .058534892/.021944735 | .080701274/.035817100 |
| Credited source images | 56 | 55 |
| Maximum source-time map-versus-Native XY/yaw, m/rad | .062381447/.002800793 | .055670283/.001886868 |
| Saved processed images: empty/positive | 612/103 | 580/128 |
| Actual distinct admitted person images | 96 | 128 |
| Confirmed standing-person XY validation error, m | .149325942 | .236688993 |
| Extra/invalid confirmed tracks | 0/0 | 0/0 |
| Postterminal stopped-odom samples | 210 | 222 |
| Actual six capture/mission job final exits | all 0 | all 0 |
| Actual independent seven-value restore | PASS | PASS |
| Reported raw lost messages | 5 | 4 |

Each run passed all 20 declared checks. Both final lists contain one stable confirmed ID 0; the unvisited default walking person remains a **miss** in the independent scorer. The full default-world scorer exits **1/pass false** in both runs: smoke mode and one person's success do not prove both-person/full-route success. Validation truth is confined to [the data record](data/depth10-live-validation-20261203.json).

All 715/708 saved PPMs join exact recorded RGB/detection headers. A separate closed-file crosscheck corroborates **224/224 actual admissions** (96+128) one-to-one against real NN boxes, matched depth and the C++ cap10 projection transformed at image time. All admitted depth source offsets are 0 ns. Maximum rounded logged-map/raw-replay differences are .000708407/.000772147m, within `sqrt(3)*0.0005+1e-9m` for three-decimal log rounding. Nearest raw odometry within 50 ms shows 54/85 admissions while moving; this is descriptive evidence, not an additional gate. Seven other trial01 real boxes were actually fence-rejected during return and were never counted as admissions. Offline eligibility does not override actual rejection or reconstruct internal Search delivery availability.

## Actual cropped-person frame

Trial01's original protocol reason incorrectly named the exact failure point; its actual indices5/6 were adjacent. The original protocol is preserved. Trial02 explicitly visits existingindex4 `(2.825,-1.555)` and thenindex5. Root's [manual source-frame review](data/depth10-cropped-frame-review-20261203.json) identifies source `16223400000000`: legs/body visible at left, head/upper body beyond the top edge, mixed person/background central ROI. This is an actual cropped appearance, **not identical pixels to the parent failure**. The original NN box was used unchanged.

![Actual source frame with person cropped at the upper edge](assets/depth10-actual-cropped-source-20261203.png)

Raw cap10 replay and the actual Search log agree: **1116/2584 valid central pixels (43.1889%)**, median depth **1.641971409 m**, source-matched depth 0 ms, actual map point `(1.274,-.918,.580) m`, stable ID 0/image 36. The source PPM and lossless display PNG are hash-pinned; manual pixels did not create a box, map point or robot goal.

## Reproduction and frozen evidence

Normal sequential project commands, using new result paths and an already reviewed Gazebo world (do not run together or over existing evidence):

```bash
bash scripts/project.sh smoke /tmp/cse180-validation/NEW-depth10-index5/result.json \
  -p smoke_waypoints:=2 -p smoke_start_index:=5
# After terminal cleanup/closure:
bash scripts/project.sh smoke /tmp/cse180-validation/NEW-depth10-index4/result.json \
  -p smoke_waypoints:=2 -p smoke_start_index:=4
```

The actual recording driver used `/tmp/cse180-depth10-live-regression-protocol-20261203/capture.rb` and `/tmp/cse180-depth10-cropped-point-protocol-20261203/capture.rb`, respectively, in owned processes. They prearm raw14, NativeV2, CameraV5 (including empty arrays) and HistoryV2, then collect actual postterminal odometry and controller readback. Their exact invocation/owner receipts and helper hashes are in the data record. Entry-point SHA256: trial01 `8ba46b333fb6647efdafbc3bf7f8f2827a74b4eaf28aedf6075a813a11b4c0ea`; trial02 `0b75fef87a1d1cef7cec79377be9c153385a7f078d4b47aade9e83e823a38fba`. Both original protocol JSONs are retained, including the correction.

Actual offline analysis commands (original outputs now exist and are immutable; choose new output directories when reproducing):

```bash
bash /tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/run-closed.sh \
  /tmp/cse180-validation/20261203-depth10-live-regression-01 \
  /tmp/cse180-depth10-trial01-closed-analysis-20261203
bash /tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/run-closed.sh \
  /tmp/cse180-validation/20261203-depth10-cropped-point-02 \
  /tmp/cse180-depth10-trial02-closed-analysis-20261203
python3 /tmp/cse180-depth10-trial01-closed-analysis-20261203/actual-admission-crosscheck.py
python3 /tmp/cse180-depth10-trial02-closed-analysis-20261203/actual-admission-crosscheck.py
```

Exact ownerPID/start and selected-inode/no-writable-FD guards passed before any SQLite reads. Canonical FILE-zstd captures were copied/hash-pinned; offline conversion and SQL used closed derivatives. Final guards passed and canonical hashes were unchanged. Both pipeline/conversion/admission exits were 0. Raw captures and generated outputs remain outside tracked source.

| Frozen artifact | SHA256 |
|---|---|
| `/tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/manifest.json` | `43b11c76f6b36691abf762b96c32cb388778cfbf47432ade4eca4e858c3ec865` |
| `/tmp/cse180-depth10-trial01-closed-analysis-20261203/final-review-manifest.json` (211pins) | `7169a66d44841deb3b79472eb1ffd7a8d4bb3af194af9290db549b8e35a9f22f` |
| `/tmp/cse180-depth10-trial02-closed-analysis-20261203/final-review-manifest.json` (244pins) | `51c08e9a3a19238321dffd4ff07972840aa78e7b7da9941e86f78de7248424db` |

## Limits and remaining checks

HistoryV2 completed its initial 90 wall-second contract in both runs, but retains `all_inputs_available=false`, `production_no_fake_points_verified=false` and `b3_acceptance_gate_pass_claimed=false`. The separate 224-admission proof is bounded to these motion traces; no injected F4/depth-dropout success is inferred. Reported raw loss 5+4 prevents a complete delivery-continuity claim. Stable repeated ID 0 ADD markers were observed; reset/reconnect acceptance remains incomplete (a second late subscriber joined after Search retired and saw no snapshots). Whole partial History outcomes are not relabeled.

Current-source F3/F4/positive-epoch F6, the complete fault matrix, full 74-stop/592-view default/unknown-person execution, complete coverage, report/package/final acceptance remain pending. Neither two short missions nor the 10 m cap proves reliable 10 m detection or widens the independently measured 2.7–8 m planning envelope. See [the range record](detector-range.md) for its historical measurement scope.
