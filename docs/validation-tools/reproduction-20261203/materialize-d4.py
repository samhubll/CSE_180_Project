#!/usr/bin/env python3
"""Reconstruct only recorded D4 text inputs in a NEW external directory.

No build, ELF copy, ROS initialization, fixture or motion. An exact worker ELF
is an external prerequisite of the preserved original CMake; see README.
"""
from pathlib import Path
import argparse,hashlib,json,shutil,subprocess
B=Path(__file__).resolve().parent;D=B/'d4-original'
CID='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
D4='d4bbdd25ca1e8bac5ec983eccc5ee32079d4828b4faa554fa9d6c8aed5b55e80'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 p=argparse.ArgumentParser();p.add_argument('project_root',type=Path);p.add_argument('new_output',type=Path,nargs='?');p.add_argument('--verify-only',action='store_true');a=p.parse_args();root=a.project_root.resolve()
 source=json.loads((D/'production-source-inputs.json').read_text());h=hashlib.sha256()
 for row in source['files']:
  rel=Path(row['path']);assert not rel.is_absolute() and '..' not in rel.parts
  f=root/rel;assert f.is_file() and f.stat().st_size==row['bytes'] and sha(f)==row['sha256'],str(f)
  h.update(str(rel).encode()+b'\0'+f.read_bytes()+b'\0')
 assert source['source_identity']==h.hexdigest()==CID
 if a.verify_only:
  print(json.dumps({'parent_source_identity':CID,'verified_parent_files':len(source['files']),'materialized':False,'build_or_ELF_or_runtime':False}));return
 assert a.new_output is not None,'Supply a NEW absolute output directory'
 out=a.new_output;assert out.is_absolute();out=out.resolve();assert not out.exists() and not out.is_relative_to(root)
 out.mkdir()
 parents=json.loads((D/'parent-inputs.json').read_text())
 for row in parents:
  rel=Path(row['path']);f=root/rel;dest=out/'snapshot'/rel.relative_to('search');dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(f,dest)
 patch=(D/'private-delta.patch').read_text();r=subprocess.run(['patch','--forward','--batch','--fuzz=0','--no-backup-if-mismatch','-p1','-d',str(out/'snapshot')],input=patch,text=True,capture_output=True)
 assert r.returncode==0,r.stdout+r.stderr
 for name in ['CMakeLists.txt','long_view_checks.cpp','production-source-inputs.json','parent-inputs.json','worker-provenance.json','variant-inputs.json','parent-source-identity.txt','variant-source-identity.txt']:
  shutil.copyfile(D/name,out/name)
 policy='snapshot/include/search/e7_long_view_policy.hpp';shutil.copyfile(D/policy,out/policy)
 inputs=json.loads((D/'variant-inputs.json').read_text())
 for row in inputs:
  f=out/row['path'];assert f.is_file() and f.stat().st_size==row['bytes'] and sha(f)==row['sha256'],row['path']
 derived=hashlib.sha256(json.dumps({'kind':'e7-long-view-depth10-9df-source-preparation','production_parent':CID,'inputs':inputs},sort_keys=True,separators=(',',':')).encode()).hexdigest();assert derived==D4
 note={'scope':'Source-only D4 reconstruction; no ELF/build/runtime or current approval','parent_source_identity':CID,'private_source_identity':D4,'zero_fuzz_patch_exit':r.returncode,'verified_variant_input_files':len(inputs),'navigator_worker_ELF_copied':False,'external_exact_worker_required_before_original_CMake':True,'expected_historical_worker_sha256':'bb3991e2ac6c752012aaeafc16fc88fbb2dc4aff7432bf173307f82b94108d04','new_ELF_or_runtime_acceptance_claimed':False}
 (out/'SOURCE-ONLY-NO-RUNTIME.json').write_text(json.dumps(note,indent=2)+'\n');print(json.dumps(note))
if __name__=='__main__':main()
