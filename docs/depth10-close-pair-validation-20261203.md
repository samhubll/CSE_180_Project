# Depth10 close-pair diagnostic — 3 December 2026

The actual one-stop E6 diagnostic completed all eight headings and returned home. Two visible people produced two genuine NN boxes with valid source-time map candidates inside the 0.6 m merge radius; Search retained one confirmed ID. This measures a close-person separation limitation. It does not prove a full mission, recognition reliability or warehouse coverage.

The validation-only D4 build (`d4bbdd25…b55e80`, production parent `9df914ef…bdb82`) changes only the private view policy to 20 distinct images/10 simulated seconds per heading. It uses existing route index17, ordinary source-time perception and home gates; no validation position enters the search algorithm. The world was originally launched from historical a956. Full hashes, actual results and evidence pins are in [the data record](data/depth10-close-pair-validation-20261203.json).

| Observed check | Actual result |
|---|---|
| Closure before conversion/SQL | Owner/session +389 exact PID/start tokens retired; six direct children; zero survivors/writable canonical FDs |
| Eight headings | 20 distinct credited images each; dwell10.042–10.084 sim s after0.5sim settling |
| Home | XY0.004677m, yaw0.034940rad; mission158.154wall/146.562sim s |
| Stopped tail | 243 samples,10.002wall/8.712sim s; all stopped; seven original Nav2 values independently restored |
| Actual profiles | AMCL likelihood-field-prob, spin/stable-goal/BT/manager settings and confidence/depth/source settings match readbacks |
| Camera/raw | 303 saved processed images:244empty/59positive; all saved PPMs join exact raw RGB/array headers and hashes;14raw topics including/map |
| Real NN output | 116 boxes;57source images contain two boxes;56two-box images have valid cap10 C++/TF candidate pairs |
| Actual merge witnesses | 39distinct source images each have two valid candidates, one actual ID0 admission and one same-source duplicate-box/invalid-track rejection |
| Admissions/markers | All40actual admissions independently corroborated;40distinct source images, stable ID0;62finite ADDs/64DELETEALLs; no invalid marker |
| Independent Native check | All160credited sources; max baseXY0.065413m/yaw0.003218rad, cameraXY0.066374m/rotation0.005450rad |

The detector used `yolov8n.pt`,320×240RGB, inference640, CPU/one thread and configured2Hz; detector/search thresholds both0.5. Depth sampling used the actual C++ functions with explicit0.3–10m, central50% boxes, >=25valid pixels/>=25%, <=20ms depth matching and image-time TF. The replay ELF is the frozen **cap10** tool, not the generic100m geometry default. Recorded candidate availability does not reconstruct internal Search delivery.

Two visually checked admitted sources,23757900000000 and23758401000000, show two complete frontal bodies. Their pixels are identical in the stationary scene, while source timestamps are distinct: these are not independent range/angle reliability trials. Both yield confidences0.879196/0.867862, support911/1026 and827/896, zero depth-time delta, and unrounded horizontal separation0.545392747m. Across56valid two-box candidate sources, separations are0.511819–0.558099m. Two recorded boxes lacked depth within20ms and were retained as unmatched inputs. The first admitted source was processed at age4.533sim s, within the unchanged5s limit; no latest-TF substitution was used.

A replayed pre-merge candidate is **not** an extra production observation. Actual logs uniquely match one box to each of40admissions within the3-decimal log-rounding bound (maximum observed discrepancy0.0006955m). Thirty-nine same-source second boxes receive the generic duplicate-box/invalid-track rejection. The source test counts the image once; ID0 becomes confirmed on distinct images. The final estimate is near one body rather than two independently reported people. Source-specific rejections, all unrounded candidates and both actual decisions are retained separately in the local review.

The unchanged C++ one-to-one scorer evaluates **all four** truths through the inherited repository scenario. It matches ID0 to close-v2-b at0.058521m and retains three misses: both unvisited default people and close-v2-a. There are no extra/invalid estimates. Its diagnostic exit1, person-scoring false and full-completion false are preserved; this one-stop run cannot satisfy a required-success/full mission.

Both actual pair roots/native IDs223/227 match the cached model and source-body review. Collision meshes are ground-aligned and separated by a0.048779m SAT projection gap; this is not a global Euclidean clearance claim. Their visual mesh extends1.669mm below ground. All25original nonrobot native poses/default IDs remained unchanged. Source truth is used only in this validation record.

The raw recorder reported **three transport-lost messages**. Its owner log also says “Owned process remained alive after real wall deadline”; actual child/owner exits0, retired tokens and zero survivors are retained alongside that warning. No perfect transport or uneventful shutdown is claimed. History's180wall cohort completed/pass, while `all_inputs_available`, `post_warmup_history_available`, `production_no_fake_points_verified` and its broad B3 acceptance claim remain false. Failed preflight01 remains exit1 with no Search/capture artifacts. The first offline analyzer failed on a missing-depth/null case; a local null-safe adapter completed with exit0. Two offline draft marker-field errors are retained. No production fix, rebuild or additional motion was performed by this analysis.

The exact local review is `/tmp/cse180-depth10-E6-close-pair02-closed-analysis-20261203`; canonical capture is `/tmp/cse180-validation/20261203-depth10-E6-close-pair-02`. Reproduction requires closed files and the pinned adapter/tools. Run closure first; copy/hash FILE-zstd inputs into a new analysis directory; save offline conversion exit; verify derivative closure before decoding. Actual commands, with output paths shown in the data record:

```bash
ruby /tmp/cse180-depth10-E6-close-pair02-closed-analysis-20261203/closed-guard.rb
source /tmp/cse180-validation/runtime-env.bash
ros2 bag convert -i ANALYSIS/conversion/input-copy -o ANALYSIS/conversion/convert.yaml
ruby ANALYSIS/adapter-v2/guard-derivative.rb ANALYSIS/conversion
ruby ANALYSIS/adapter-v2/decode_selected.rb CLOSED_RUN ANALYSIS/conversion ANALYSIS/decoded
python3 ANALYSIS/adapter-v2/analyze.py CLOSED_RUN ANALYSIS/decoded ANALYSIS/report02
python3 ANALYSIS/review.py
/MRTP/CSE180/build/search/score_mission CLOSED_RUN/hold.json /MRTP/CSE180/src/CSE_180_Project/docs/scenarios.json close-pair-frontal-separated-v2 ANALYSIS/cpp-all-four-score.json
```

Use a new output directory and preserve scorer exit1. The local adapter diff changes only closure/file/schema/cohort binding and null handling; the C++ ROI/math is unchanged. Original smoke16 guards and single-fixture context must not be applied unchanged. Raw images/bags stay local and ignored; these concise records do not constitute the final workspace archive.
