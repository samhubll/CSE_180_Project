#!/usr/bin/env python3
"""Read-only source/hash verifier; never imports runtime/analysis programs."""
from pathlib import Path
import hashlib,json
B=Path(__file__).resolve().parent;P=B.parents[2]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 m=json.loads((B/'source-inventory.json').read_text());checked=0
 for row in m['original_source_files']+m.get('generated_source_files',[]):
  rel=Path(row['stored_path']);assert not rel.is_absolute() and '..' not in rel.parts
  p=B/rel;assert p.is_file() and not p.is_symlink() and p.stat().st_size==row['bytes'] and sha(p)==row['sha256'],str(p)
  assert not p.read_bytes().startswith(b'\x7fELF');checked+=1
 forbidden={'.pt','.onnx','.png','.jpg','.jpeg','.ppm','.bin','.db3','.zstd','.zip','.gz','.tgz','.o','.a','.so'}
 for p in B.rglob('*'):
  assert not p.is_symlink(),str(p)
  if p.is_file():
   assert p.suffix not in forbidden and p.name not in ['process-events.tsv','survivors.tsv','owner.pid','owner.start_ticks','session.ready'] and not p.name.endswith('.token.json'),str(p)
 pins=json.loads((B/'collectors/source-pins.json').read_text())['sources']
 for name,expected in pins.items():
  p=P/name if name.startswith('search/') else P/'docs/validation-tools'/name
  assert sha(p)==expected,str(p)
 cap=B/'capture-v16/manifest.json';adapter=B/'closed-full-v16/manifest.json'
 assert sha(cap)==m['frozen_capture_v16_original_manifest']['sha256']
 assert sha(adapter)==m['frozen_closed_adapter_v16_original_manifest']['sha256']
 assert (B/'roi-cap10/roi_replay.cpp').read_text().count('options.max_depth_m=10.0')==3
 assert (P/'docs/validation-tools/COLCON_IGNORE').is_file() and (B/'COLCON_IGNORE').is_file()
 print(json.dumps({'source_and_metadata_files_verified':checked,'collector_and_perception_source_pins':len(pins),'no_binary_raw_or_symlink':True,'original_v16_manifests_byte_exact':True,'configure_build_archive_runtime_performed':False,'G3_pass_claimed':False}))
if __name__=='__main__':main()
