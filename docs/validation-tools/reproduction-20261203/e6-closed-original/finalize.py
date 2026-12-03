#!/usr/bin/env python3
"""Seal only completed closed E6 evidence; write two NEW public summaries."""
from pathlib import Path
import json,hashlib,datetime,collections,math
B=Path(__file__).resolve().parent;R=Path('/tmp/cse180-validation/20261203-depth10-E6-close-pair-02');P=Path('/MRTP/CSE180/src/CSE_180_Project')
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for x in iter(lambda:f.read(1048576),b''):h.update(x)
 return h.hexdigest()
def pin(p):return {'path':str(p),'bytes':p.stat().st_size,'sha256':sha(p)}
A=json.loads((B/'report02/analysis.json').read_text());J=json.loads((B/'independent-review.json').read_text());V=json.loads((B/'visual-review.json').read_text());proof=json.loads((B/'conversion/input-manifest.json').read_text())
assert J['all_bounded_checks_pass'] and all(J['checks'].values()) and V['two_actual_bodies_visually_supported']
assert all(sha(Path(p['path']))==p['sha256'] and Path(p['path']).stat().st_size==p['bytes'] for p in proof['canonical'])
assert all(sha(Path(p['PPM']))==p['PPM_sha256'] and sha(Path(p['PNG']))==p['PNG_sha256'] for p in V['sources'])
assert json.loads((B/'closed-final.json').read_text())['closed_guard_pass'] and json.loads((B/'derivative-closed-final.json').read_text())['writer_fds']==0
J['human_visibility_review']={'receipt':pin(B/'visual-review.json'),'two_actual_bodies_visible':True,'distinct_source_images':2,'pixel_identical_stationary_appearance':True,'not_independent_reliability_trials':True}
J['E6_diagnostic_record_complete']=True;J['E6_acceptance_claimed']=False
J['preserved_limitations']['offline_review_marker_schema_drafting_failures']=[1,1]
J['canonical_compressed_hashes_after_analysis_unchanged']=True
(B/'independent-review.json').write_text(json.dumps(J,indent=2)+'\n')
exits={name:int((B/path).read_text().strip()) for name,path in {'closed_before_conversion':'closed-before-conversion.exit','offline_convert':'conversion/convert.exit','raw_decoder':'decode.exit','offline_analyzer_attempt01':'analysis.exit','offline_analyzer_null_safe_attempt02':'analysis02.exit','final_independent_review':'review.actual.exit','cpp_all_four_diagnostic_scorer':'cpp-all-four-score.exit','closed_final':'closed-final.exit','derivative_closed_final':'derivative-closed-final.exit'}.items()}
inputs=[B/'independent-review.json',B/'actual-admission-crosscheck.json',B/'pair-candidate-witnesses.json',B/'Native-source-checks.json',B/'profiles-and-restoration.json',B/'visual-review.json',B/'witness-image-conversions.json',B/'closed-before-conversion.json',B/'closed-final.json',B/'derivative-closed-before-SQL.json',B/'derivative-closed-final.json',B/'failed-preflight01-closure.json',B/'conversion/input-manifest.json',B/'cpp-all-four-score.json',B/'adapter.diff',B/'adapter-null-safe.diff',B/'review.py',B/'closed-guard.rb',R/'hold.json',R/'protocol.json',R/'root-review.json',R/'aggregate.json',R/'hold.log',R/'recorder.log',R/'driver-owner/launch.log',R/'camera/manifest.json',R/'camera/frames.jsonl',R/'native-poses.meta.json',R/'stopped-odom.json',P/'docs/scenarios.json',Path('/tmp/cse180-depth10-smoke16-closed-audit-9df-20261203/build/roi_replay'),Path('/tmp/cse180-depth10-E6-pair-body-review-20261203/source-body-native-review.json')]
public={'scope':'Actual CLOSED private E6 close-pair diagnostic; validation coordinates only; no full mission or complete coverage claim','scenario_id':'close-pair-frontal-separated-v2','diagnostic_measurement_complete':True,'variant_source_identity':J['variant_source_identity'],'production_parent_source_identity':J['production_parent_source_identity'],'world_launch_parent_source_identity':'a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a','run':str(R),'analysis':str(B),'actual_exits':exits,'exact_closed_guard':json.loads((B/'closed-final.json').read_text()),'bounded_checks':J['checks'],'actual_mission':J['actual_mission'],'captured_sources':J['saved_images'],'actual_admissions':J['actual_admissions'],'actual_rejections':J['actual_rejections'],'native_source_validation':J['Native'],'post_terminal_stopped_tail':J['post_terminal_stop'],'markers':J['markers'],'all_four_one_to_one_score':J['all_four_score'],'human_visibility_review':J['human_visibility_review'],'original_History_flags_unchanged':J['original_History_flags'],'preserved_limitations':J['preserved_limitations'],'canonical_compressed_raw_hashes_unchanged':True,'source_body_placement':{'native_ids':[223,227],'root_spacing_m':.55,'collision_SAT_projection_gap_m':.048778999999999684,'collision_min_Z_m':0.0,'visual_min_Z_m':-.001669,'all25_original_nonrobot_native_poses_unchanged':True,'receipt':pin(Path('/tmp/cse180-depth10-E6-pair-body-review-20261203/source-body-native-review.json'))},'settings':{'model':'yolov8n.pt','device':'cpu','cpu_threads':1,'image_resolution':[320,240],'inference_size':640,'max_detector_rate_hz':2.0,'detector_confidence_threshold':.5,'search_min_confidence':.5,'depth_usable_m':[.3,10.0],'depth_tolerance_ms':20,'minimum_central_ROI_support_pixels':25,'minimum_central_ROI_support_fraction':.25,'merge_radius_m':.6,'confirmation_distinct_images':2,'private_view_minimum_images':20,'private_view_minimum_dwell_sim_sec':10,'settle_sim_sec':.5},'interpretation':'Two separately recognized people with valid premerge map candidates <0.6m remain one actual stable confirmed track. The first candidate increments the track once per source; the second same-source box is rejected rather than counted again. This diagnostic demonstrates the intended merge-distance limitation, not successful separation of close people.','reliability_claimed':False,'production_acceptance_or_full_mission_claimed':False,'E7_or_complete_coverage_claimed':False,'evidence': [pin(p) for p in inputs]}
md=P/'docs/depth10-close-pair-validation-20261203.md';data=P/'docs/data/depth10-close-pair-validation-20261203.json';assert not md.exists() and not data.exists()
data.write_text(json.dumps(public,indent=2)+'\n')
md.write_text('''# Depth10 close-pair diagnostic — 3 December 2026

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
''')
paths=[p for p in B.rglob('*') if p.is_file() and p.name!='final-review-manifest.json' and 'conversion' not in p.relative_to(B).parts and not p.name.endswith('.pyc')]+inputs+[md,data]
manifest={'scope':'Sealed actual closed E6 diagnostic review; all failures/limitations retained','recorded_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'variant_source_identity':J['variant_source_identity'],'production_parent_source_identity':J['production_parent_source_identity'],'diagnostic_record_complete':True,'canonical_compressed_inputs':proof['canonical'],'canonical_hashes_unchanged':True,'actual_exits':exits,'artifact_pins':[pin(p) for p in sorted(set(paths))],'generated_bulk_conversion_SQLite_excluded_from_manifest':'Regenerable closed derivatives; canonical compressed chunks are pinned, decoder performs integrity_check. Original raw bag is retained.','production_acceptance_or_E7_claimed':False}
(B/'final-review-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps({'public_files':[str(md),str(data)],'manifest':str(B/'final-review-manifest.json'),'manifest_sha256':sha(B/'final-review-manifest.json'),'review_sha256':sha(B/'independent-review.json'),'checks':len(J['checks']),'all_bounded_checks_pass':True,'actual_merge_witnesses':39,'all_four_score_exit':exits['cpp_all_four_diagnostic_scorer']},indent=2))
