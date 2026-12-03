# Positive depth-loss retry03 validation — December 3, 2026

The declared **F3 source, selected-action/stop and normal-recovery data checks passed** in closed retry03. The canonical case owner recorded requested/final exit **0** and zero survivors. **Outer supervision remains unresolved:** root reported tool session73204 exit **143**, and `/tmp/cse180-validation/20261203-depth10-positive-F3-03-driver.exit` was absent at review. This record uses the independently closed canonical owner receipt for the case API; it does not invent an outer exit0 or claim full-project completion.

The [earlier retry02 recovery failure](depth10-depth-recovery-failure-20261203.md) remains failed2/8/nohome, and the earlier pre-Search startup failure remains failed. Both are preserved separately. No production C++, thresholds, time tolerances, depth cap or recovery acceptance criteria changed between retry02 and retry03. A successful retry does not identify or repair the earlier receive-side failure's precise cause.

## Actual current-source results

Both missions used source `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`, existing route index17, one waypoint/eight headings, confidence0.5 and usable depth0.3–10m. Actual AMCL LFP20/alpha4=0.2 and BT200 profiles matched; the continuing warehouse launch's older parent identity was not relabeled. All simulation-facing collectors/nodes used simulated time, and all movement stayed in Gazebo. Person positions were validation inputs only.

| Measurement | Intentional depth loss | Ordinary unremapped recovery |
|---|---:|---:|
| Mission status /reason |failed /`live_rgb_depth_calibration_detector` |completed /`all_required_views_and_home_verified` |
| Wall duration, seconds |16.805737090 |97.003978284 |
| Simulated duration, seconds |12.495 |81.552 |
| Completed views |0/8 |8/8 |
| Recorded-home action |not performed |success |
| Recorded-home XY/yaw error, m/rad |unverified |.003302671846/.061849671921 |
| Actual Search exit |1, expected fault |0 |
| Actual recorder /NativeV2 /CameraV5 exits |0/0/0 |0/0/0 |
| Controller readback |all seven restored |all seven restored |

All13 original candidate-assessment checks reproduced independently. Recovery had no missed views, a valid home epoch, successful home action, `stopped=true` and all cleanup acknowledgments. Every credited recovery view passed the existing source-image pose/timing checker:28 logged distinct credited sources across eight views satisfied their logged stationary interval, source-time pose/heading/velocity and3D TF requirements. This checks the recorded credited-image evidence, not every internal control update.

The selected main Navigate UUID `96664b06fe619210b0a640c43ff58f0d` was independently observed EXECUTING→SUCCEEDED before the depth-loss challenge. Eight primary C++ observer checks passed raw-JSON recomputation, including **20.412 simulated seconds** of fresh stopped odometry, finite zero commands, no invalid/nonzero/gapped stopped samples and no unresolved observed active goals. Recovery's stopped result is mission-reported; this packet does not claim an additional independent three-second postterminal recovery-stop observation.

## Genuine positive missing-depth witnesses

The owned depth relay was actually STOPped and CONTinued; its same PID/start token was restored in stateS. RGB and detector inference continued. The measured source advance was:

```text
last complete relay depth source  22857201000000 ns
genuine processed image source   22861902000000 ns
source gap                       4.701 sim seconds
```

Independent History's last observed private depth source was `22857402000000`ns, a distinct observer receipt. Nine genuine positive source images, `22860402000000` through `22864401000000`ns, each had real NN boxes and hash-verified source RGB; each was at least three simulated seconds newer than that observed private depth. Two actual positive source images had also been verified before Search started.

Search admitted **none** of the nine gap sources and completed **zero fault views**. History's missing-depth decisions and Search's production rejection reasons are kept separate: Search logged the closed localization-observation fence after finalization at these sources. No production `unmatched_depth` reason is invented for them, and whole-run no-fake-point/B3 acceptance is not inferred from this bounded suppression evidence.

The existing wire checker was rerun against closed main SQLite and passed exact original serialized depth/header equality with exit0. It does not prove delivery to Search. The new offline adapter corrected only an output-path variable shadowing bug in its destination-redirection helper; SQL queries, original byte/header checks and fault criteria stayed unchanged. The frozen retry02 adapter and evidence were not modified.

## Recording completeness and unresolved scope

Both NativeV2 and CameraV5 collectors completed without interruption and covered their actual mission terminal intervals. Native recording success is not a warehouse-wide localization-accuracy claim. Both finalized raw bags contained all14 required topics. All218 saved PPM byte counts, SHA256 hashes and exact RGB/array headers were verified: main44 positive images; recovery42 positive and132 empty images. Camera reported no capture drops. This does not assert loss-free Search delivery.

Recovery's logged depth-buffer occupancy was14,56 during startup, then80–81 frames. Its140 processing records had image ages0.246–0.450sim seconds, median0.312; CameraV5's174 recovery receipts had ages0.213–0.414, median0.291. These differ from failed retry02's sparse buffer and delayed processing, but they do not establish a transport fix. Processing time is not detector callback receipt.

Original partial flags remain: History exit1, `collection_completed=false`, `interrupted=true`, signal15, `pass=false`, `a4_contract_pass=false`, `all_inputs_available=false`, `production_no_fake_points_verified=false`, `b3_acceptance_gate_pass_claimed=false`. The secondary zero-only guard remains **UNVERIFIED**, despite its separately extracted9.324sim fresh-zero window. Primary selected-action evidence supplies the scoped main-stop proof; neither partial observer is relabeled.

Before SQL, two owner/session and nine core/relay PID-start tokens were retired;348 selected inodes had zero writable descriptors and no inspection errors. All six recording exits were zero. The post-analysis descriptor check also passed. The relay input/output comparison was the only SQLite content inspection in this evidence unit; no active case was read. No production edit, runtime command, build, Git action or acceptance-record update was performed by this review.

## Reproduction and frozen evidence

The actual owner command used the frozen F3-only v3 runner, original bounded1800wall+120grace and ordinary index17 recovery. Its full argv is retained in the [data record](data/depth10-positive-depth-loss-validation-20261203.json). The actual closed audit command exited0:

```bash
ruby /tmp/cse180-depth10-F3-03-closed-audit-20261203/review.rb \
  /tmp/cse180-depth10-F3-03-root-message-review-20261203.json \
  /tmp/cse180-depth10-F3-03-closed-review-20261203
```

Use new output paths and renew PID/start/FD checks for another offline review; archived outputs are immutable. The root-message review attributes session143 to root's actual report and independently checks that the outer exit receipt is absent. It is not fabricated proof of outer success.

| Frozen artifact | SHA256 |
|---|---|
| New03-only offline adapter |`88addeffed135494907c32e7d0aa969f68b42a84a2ac97c6f9678151c5f0e6bb` |
| Thin independent closed review |`3f4d7a5acf9e06072a360cbe04b15a6c436886973a8e87859e58a86364f9170e` |
| Source-image/view supplement |`bcaa4b13fc93f145cce4cc7a21d174689c085fd74510fd33d9eaf9b14d61ec9b` |

The supplement pins original missions, profiles, controller readbacks, commands, observer flags and all218 source PPMs. No full mission, complete coverage, E7, general detector reliability, whole-run B3 or final acceptance is established here. Root must assess the outer-supervision discrepancy separately from the independently passing bounded F3 case data.
