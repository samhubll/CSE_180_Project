#!/usr/bin/env python3
"""Offline standalone C++ proof replay; never initializes ROS or controls Gazebo."""
from pathlib import Path
import argparse,hashlib,json,subprocess,datetime,sys
B=Path(__file__).resolve().parent
p=argparse.ArgumentParser(description=__doc__);p.add_argument('new_output',type=Path);p.add_argument('--fuel-cache',type=Path,help='Replacement for the recorded fuel.gazebosim.org cache root');a=p.parse_args()
O=a.new_output.expanduser().absolute();assert not O.exists(),'Use a NEW output directory';O.mkdir(mode=0o700,parents=True)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pin(p):p=Path(p);return {'path':str(p),'bytes':p.stat().st_size,'sha256':sha(p)}
prov=json.loads((B/'records/source-provenance.json').read_text());original=json.loads((B/'records/original-proof-receipt.json').read_text())
assert sha(B/'prove-broader-north.cpp')==prov['portable_source']['sha256']
assert sha(B/'history/actual-compiled-source.cpp')==prov['actual_compiled_source']['sha256']
s=(B/'prove-broader-north.cpp').read_text();delta=prov['only_source_delta'];assert s.replace(delta['new_include'],delta['old_include'])==(B/'history/actual-compiled-source.cpp').read_text()
assert sha(B/'records/actual-result.json')==prov['original_result_sha256']
for row in prov['staged_filtered_tables']:assert sha(B/'inputs'/Path(row['path']).name)==row['sha256']
for name in ['body-occupancy.cpp','geometry.hpp']:
 expected=next(x['sha256'] for x in original['input_pins_verified_before_and_after'] if x['path'].endswith('/'+name));path=B/'support'/('coverage-tools' if name.endswith('.cpp') else 'coverage-boundary-tools')/name;assert sha(path)==expected
resources=json.loads((B/'inputs/resource-pins.json').read_text());prefix=resources['original_fuel_prefix'];replacement=str(a.fuel_cache.expanduser().absolute()) if a.fuel_cache else prefix
remap=lambda s:replacement+s[len(prefix):] if isinstance(s,str) and s.startswith(prefix+'/') else s
resource_pins=[]
for row in resources['resources']:
 path=Path(remap(row['path']));assert path.is_file(),f'Missing source resource: {path}';actual=pin(path);assert actual['bytes']==row['bytes'] and actual['sha256']==row['sha256'],f'Source resource changed: {path}';resource_pins.append(actual)
def walk(x):
 if isinstance(x,dict):return {k:walk(v) for k,v in x.items()}
 if isinstance(x,list):return [walk(v) for v in x]
 return remap(x)
for name in ['source-world-scene.json','source-bodies.json']:(O/name).write_text(json.dumps(walk(json.loads((B/'inputs'/name).read_text())),indent=2)+'\n')
compile=['nice','-n15','g++','-std=c++17','-O1','-Wall','-Wextra','-Wpedantic',str(B/'prove-broader-north.cpp'),'-o',str(O/'prove-broader-north')]
with (O/'build.log').open('x') as log:built=subprocess.run(compile,stdout=log,stderr=subprocess.STDOUT)
(O/'build.exit').write_text(str(built.returncode)+'\n')
if built.returncode:raise SystemExit(built.returncode)
command=['nice','-n15',str(O/'prove-broader-north'),str(O/'source-world-scene.json'),str(O/'source-bodies.json'),str(B/'inputs/exterior-male.csv'),str(B/'inputs/exterior-female.csv'),str(O/'proof')]
with (O/'proof.log').open('x') as log:ran=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=60)
(O/'proof.exit').write_text(str(ran.returncode)+'\n')
if ran.returncode:raise SystemExit(ran.returncode)
result=O/'proof/result.json';selected=O/'proof/selected-cells.json';assert result.read_bytes()==(B/'records/actual-result.json').read_bytes();assert sha(selected)==prov['original_selected_cells_json_sha256']
for row in resource_pins:assert pin(row['path'])==row
receipt={'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'Actual source-only portable replay: isolated one-process C++ build and proof, no ROS/runtime/control/original-workspace build','compile_command':compile,'build_exit':built.returncode,'proof_command':command,'proof_exit':ran.returncode,'result_byte_identical_to_original':True,'exact_selected_1695_body_records_SHA_identical':True,'source':pin(B/'prove-broader-north.cpp'),'binary':pin(O/'prove-broader-north'),'result':pin(result),'selected_records':pin(selected),'resources_verified_before_and_after':resource_pins,'E7_PASS_claimed':False}
(O/'reproduction.json').write_text(json.dumps(receipt,indent=2)+'\n');print(json.dumps({'output':str(O),'build_exit':0,'proof_exit':0,'result_and_selected_cells_identical':True,'E7_PASS_claimed':False}))
