#!/usr/bin/env python3
"""Static code and synthetic checks only; never inspects future/current runtime."""
from pathlib import Path
import ast,hashlib,json,subprocess,os
B=Path(__file__).resolve().parent
checks={}
checks['target_binding_unrun']=json.loads((B/'binding.json').read_text())['full_execution_PASS'] is False
checks['CPP_ROI_source_exact_current_cap10']= (B/'roi_replay.cpp').read_bytes()==Path('/tmp/cse180-depth-cap-comparison-20261203/roi_replay.cpp').read_bytes()
checks['CPP_perception_source_exact_current']= (B/'parent/perception.cpp').read_bytes()==Path('/MRTP/CSE180/src/CSE_180_Project/search/src/perception.cpp').read_bytes()
checks['CPP_perception_header_exact_current']= (B/'parent/include/search/perception.hpp').read_bytes()==Path('/MRTP/CSE180/src/CSE_180_Project/search/include/search/perception.hpp').read_bytes()
checks['CPP_scorer_source_exact_current']= (B/'score_mission.cpp').read_bytes()==Path('/MRTP/CSE180/src/CSE_180_Project/search/test/score_mission.cpp').read_bytes()
checks['ROI_explicit_cap10']='options.max_depth_m=10.0' in (B/'roi_replay.cpp').read_text()
checks['whole_driver_guard_present']="outer=run+'-driver-owner'" in (B/'closed_guards.rb').read_text()
checks['discovered_tokens_and_writableFD_guard_present']='known_tokens_retired!' in (B/'closed_guards.rb').read_text() and 'Selected evidence writable' in (B/'closed_guards.rb').read_text()
checks['DEFAULT_only_v16_source_protocol']=all(x in (B/'closed_guards.rb').read_text() for x in ['full-default74-depth10-evidence-v16',"p['scenario_id']=='default-world'","p['views']==592"])
checks['original_camera_and_derivative_provenance_separate']=all(x in (B/'decode_selected.rb').read_text() for x in ['original_saved_camera_sources','raw_credited_reconstruction','saved_by_CameraV5'])
checks['missing_positive_capture_not_relabelled']= "set(d['original_saved_camera_sources'])" in (B/'summarize.py').read_text()
checks['actual_source_log_admission_authority']=all(x in (B/'summarize.py').read_text() for x in ["missionlog.count('Observation source=')",'log_count==parsed_count','all_actual_admissions_raw_CPP_map_corrob'])
checks['history_original_flags_and_duration_retained']=all(x in (B/'summarize.py').read_text() for x in ["history.get('collection_wall_sec',0)>=1800",'production_no_fake_points_verified','UNVERIFIED_REPRESENTATIVE_INITIAL1800WALL_ONLY'])
checks['actual10wall_sidecar_retained']= "z.get('planned_collection_wall_sec')==10.0" in (B/'summarize.py').read_text()
syntax=[]
for p in sorted(B.glob('*')):
 if p.suffix=='.py':ast.parse(p.read_text(),filename=str(p));syntax.append(str(p))
 elif p.suffix in ('.rb','.sh'):
  cmd=['ruby','-c',str(p)] if p.suffix=='.rb' else ['bash','-n',str(p)];r=subprocess.run(cmd,capture_output=True,text=True);assert r.returncode==0,(p,r.stderr,r.stdout);syntax.append(str(p))
r=subprocess.run(['python3',str(B/'guard-tests.py')],capture_output=True,text=True);assert r.returncode==0,r.stderr
# Geometry/ROI bodies and existing ELF bytes unchanged; no new ELF test is run.
capture=json.loads((B/'capture-binding.json').read_text());capfile=Path(capture['capture_manifest']['path']);cap=json.loads(capfile.read_text())
checks['actual_frozen_v16_capture_manifest_bound']=hashlib.sha256(capfile.read_bytes()).hexdigest()==capture['capture_manifest']['sha256'] and cap['capture_plan_id']=='full-default74-depth10-evidence-v16' and cap['all16_FULL_manual_flags_false'] is True and cap['runtime_ready'] is False
checks['runtime_analysis_bodies_unchanged_from_v14']=all((B/rel).read_bytes()==(Path('/tmp/cse180-depth10-full74-closed-audit-9df-v14-20261203')/rel).read_bytes() for rel in ['analyze.py', 'decode_selected.rb', 'actual-admission-crosscheck.py', 'native_geometry.py', 'summarize.py', 'roi_replay.cpp', 'score_mission.cpp', 'camera_cdr.rb', 'prepare_conversion.rb', 'guard-derivative.rb', 'independent-restoration.rb', 'verify-freeze.rb', 'parent/perception.cpp', 'parent/include/search/perception.hpp'])
assert all(checks.values()),checks
result={'scope':'Static code, byte-identical current CPP and synthetic guards; no runtime/SQL/future paths read','static_checks':checks,'static_passed':len(checks),'syntax_files':syntax,'ownership_checks':json.loads((B/'guard-tests.json').read_text())['passed'],'geometry_CPP_ROI_not_rerun':'Unchanged bodies/ELFs; historical v14 receipts retained','full_run_status':'UNRUN','acceptance_PASS':False}
(B/'preparation-checks.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'static':len(checks),'syntax':len(syntax),'ownership_synthetic':result['ownership_checks'],'live':'UNRUN'}))
