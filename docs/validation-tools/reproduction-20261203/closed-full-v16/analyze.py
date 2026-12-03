#!/usr/bin/env python3
# Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
"""OFFLINE source evidence. No ROS imports, no truth goals or invented boxes."""
import bisect,collections,hashlib,json,math,pathlib,re,struct,subprocess,sys
from PIL import Image,ImageDraw

BUNDLE=pathlib.Path(__file__).resolve().parent
def pin(p):
 p=pathlib.Path(p);return dict(path=str(p),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def quat(q):
 if len(q)!=4 or not all(math.isfinite(v) for v in q) or abs(sum(v*v for v in q)-1)>1e-6:raise ValueError('nonunit/nonfinite quaternion')
 return q
def mul(a,b):
 x,y,z,w=a;X,Y,Z,W=b
 return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]
def rotate(q,p):return mul(mul(q,p+[0]),[-q[0],-q[1],-q[2],q[3]])[:3]
def compose(a,b):
 rp=rotate(a[1],b[0]);return ([v+w for v,w in zip(a[0],rp)],quat(mul(a[1],b[1])))
def slerp(a,b,f):
 dot=sum(x*y for x,y in zip(a,b))
 if dot<0:b=[-x for x in b];dot=-dot
 t=math.acos(max(-1,min(1,dot)))
 q=a if t<1e-12 else [(math.sin((1-f)*t)*x+math.sin(f*t)*y)/math.sin(t) for x,y in zip(a,b)]
 n=math.sqrt(sum(x*x for x in q));return quat([x/n for x in q])
def tf_lookup(d,t,child,root='map'):
 # Index immutable recorded TF once; each image query stays O(edges*log(samples)).
 if '_tf_index' not in d:
  static={};by=collections.defaultdict(dict)
  for v in d['static']:
   key=(v['frame'],v['child']);item=(v['translation'],quat(v['quaternion']))
   if key in static and static[key]!=item:raise ValueError('conflicting static TF')
   static[key]=item
  for v in d['tf']:
   key=(v['frame'],v['child']);old=by[key].get(v['source_ns'])
   if key in static:raise ValueError('same TF edge both static and dynamic')
   if old and (old['translation']!=v['translation'] or old['quaternion']!=v['quaternion']):raise ValueError('conflicting source TF')
   by[key][v['source_ns']]=v
  d['_tf_index']=(static,{key:(sorted(rows),rows) for key,rows in by.items()})
 static,by=d['_tf_index'];edges=static.copy();proof=[]
 for key,(ts,rows) in by.items():
  i=bisect.bisect_left(ts,t)
  if i==len(ts) or (i==0 and ts[i]!=t):continue
  b=rows[ts[i]];a=b if ts[i]==t else rows[ts[i-1]]
  limit=None if key==('map','odom') else 50_000_000
  if limit is not None and max(t-a['source_ns'],b['source_ns']-t)>limit:continue
  f=0 if a['source_ns']==b['source_ns'] else (t-a['source_ns'])/(b['source_ns']-a['source_ns'])
  edges[key]=([v+(w-v)*f for v,w in zip(a['translation'],b['translation'])],slerp(a['quaternion'],b['quaternion'],f))
  proof.append(dict(parent=key[0],child=key[1],source_brackets_ns=[a['source_ns'],b['source_ns']],receipt_ns=[a['receipt_ns'],b['receipt_ns']],maximum_bracket_ns=limit))
 result=([0.,0.,0.],[0.,0.,0.,1.]);node=child;seen=set();chain=[]
 while node!=root:
  if node in seen:raise ValueError('TF cycle')
  seen.add(node);parents=[(k,v) for k,v in edges.items() if k[1]==node]
  if len(parents)!=1:raise ValueError('missing/ambiguous exact-source TF '+node)
  (parent,_),edge=parents[0];result=compose(edge,result);chain.append((parent,node));node=parent
 return dict(translation=result[0],rotation_xyzw=result[1],chain=chain,brackets=[v for v in proof if (v['parent'],v['child']) in chain],source_ns=t,root_frame=root,latest_or_extrapolation_used=False)
def central_support(dep,b):
 w=dep['width'];h=dep['height'];cx=b['center_x'];cy=b['center_y']
 bounds=[cx-b['size_x']*.25,cx+b['size_x']*.25,cy-b['size_y']*.25,cy+b['size_y']*.25]
 if not all(math.isfinite(v) for v in bounds) or (not math.isfinite(b['theta']) or abs(b['theta'])>1e-9) or b['size_x']<=0 or b['size_y']<=0:return dict(reason='invalid/rotated real box')
 x0=math.floor(max(0,min(w,bounds[0])));x1=math.ceil(max(0,min(w,bounds[1])));y0=math.floor(max(0,min(h,bounds[2])));y1=math.ceil(max(0,min(h,bounds[3])))
 total=max(0,x1-x0)*max(0,y1-y0);valid=0
 if dep['encoding']!='32FC1' or dep['step']<w*4:return dict(reason='unsupported depth layout diagnostic')
 payload=pathlib.Path(dep['file']).read_bytes();fmt='>f' if dep['endian'] else '<f'
 for y in range(y0,y1):
  for x in range(x0,x1):
   v=struct.unpack_from(fmt,payload,y*dep['step']+x*4)[0]
   valid+=math.isfinite(v) and .3<=v<=10.0
 return dict(clipped_central_ROI_xyxy=[x0,y0,x1,y1],valid_pixels=valid,total_pixels=total,valid_fraction=valid/total if total else 0,production_support_threshold_satisfied=total>0 and valid>=25 and valid/total>=.25)
def contactsheet(rows,run,path,title):
 if not rows:return
 columns=5;tilew=320;tileh=270;sheet=Image.new('RGB',(columns*tilew,math.ceil(len(rows)/columns)*tileh),'#202020');draw=ImageDraw.Draw(sheet)
 for n,f in enumerate(rows):
  im=Image.open(run/'camera'/f['file']).convert('RGB');assert im.size==(320,240)
  # Only actual detector boxes are drawn. Source files remain unchanged.
  marks=ImageDraw.Draw(im)
  for b in f['boxes']:
   cx=b['center_x'];cy=b['center_y'];w=b['size_x'];h=b['size_y'];marks.rectangle((cx-w/2,cy-h/2,cx+w/2,cy+h/2),outline='red',width=1)
  x=(n%columns)*tilew;y=(n//columns)*tileh;sheet.paste(im,(x,y));draw.text((x+3,y+242),f"{f['source_ns']} ns | real boxes {len(f['boxes'])}",fill='white');draw.text((x+3,y+255),title,fill='white')
 sheet.save(path)
def view_source_checks(view):
 sources=view['source_stamps'];poses=view['image_poses'];target=view['target'];errors=[]
 def require(ok,reason):
  if not ok:errors.append(reason)
 require(len(set(sources))==len(sources),'duplicate credited source')
 require(sorted(p['source_ns'] for p in poses)==sorted(sources),'image poses do not match credited sources')
 require(view['settled_after_ns']-view['stationary_since_ns']==500_000_000,'settle duration differs from0.5sim')
 require(view['completed_ns']-view['settled_after_ns']>=2_000_000_000,'logged dwell shorter than2sim')
 require(view['stationary_through_ns']>=view['settled_after_ns']+2_000_000_000,'logged stationary interval shorter than2sim')
 for p in poses:
  t=p['source_ns'];label=str(t)
  require(view['settled_after_ns']<t<=view['stationary_through_ns'],label+' outside post-settle stationary source interval')
  numeric=[p[k] for k in ['x','y','yaw','linear_speed','angular_speed']]
  require(all(math.isfinite(x) for x in numeric),label+' nonfinite source pose/speed')
  if all(math.isfinite(x) for x in numeric):
   require(math.hypot(p['x']-target['x'],p['y']-target['y'])<=target['position_tolerance_m'],label+' source XY gate')
   require(abs(math.atan2(math.sin(p['yaw']-target['yaw']),math.cos(p['yaw']-target['yaw'])))<=math.pi/18,label+' source heading gate')
   require(abs(p['linear_speed'])<=.02 and abs(p['angular_speed'])<=.03,label+' source stopped gate')
  require(p.get('source_time_3d_tf_available') is True,label+' missing image-time3D TF')
  for key in ['base_transform_at_image','optical_transform_at_image']:
   try:
    transform=p[key];quat(transform['rotation_xyzw']);require(all(math.isfinite(x) for x in transform['translation']),label+' nonfinite '+key)
   except (KeyError,ValueError):errors.append(label+' invalid '+key)
 return dict(logged_source_pose_and_timing_checks_pass=not errors,errors=errors,scope='Actual credited image-time records plus logged interval endpoints; not every internal control update')

def self_test():
 checks=0
 def ck(v):
  nonlocal checks
  checks+=1
  if not v:raise AssertionError(checks)
 ck(max([19_999_999,20_000_000])<=20_000_000);ck(20_000_001>20_000_000)
 ck(rotate([0,0,0,1],[1,2,3])==[1,2,3]);ck(abs(rotate([0,0,math.sqrt(.5),math.sqrt(.5)],[1,0,0])[1]-1)<1e-12)
 ck(compose(([1,0,0],[0,0,0,1]),([2,0,0],[0,0,0,1]))[0]==[3,0,0])
 ck(abs(slerp([0,0,0,1],[0,0,0,-1],.5)[3]-1)<1e-12)
 try:quat([0,0,0,0]);ck(False)
 except ValueError:ck(True)
 fixture=dict(static=[dict(frame='base',child='optical',translation=[0,0,0],quaternion=[0,0,0,1])],tf=[dict(frame='map',child='base',translation=[t,0,0],quaternion=[0,0,0,1],source_ns=t,receipt_ns=t) for t in [10,20]])
 ck(tf_lookup(fixture,15,'optical')['translation']==[15.,0.,0.])
 for t in [9,21]:
  try:tf_lookup(fixture,t,'optical');ck(False)
  except ValueError:ck(True)
 print(json.dumps(dict(offline_checks=checks,pass_=True,live_evidence=False)));return
def main():
 if sys.argv[1:]==['--self-test']:self_test();return
 if len(sys.argv)!=4:raise SystemExit('Usage analyze.py CLOSED_RUN DECODED_DIRECTORY NEW_REPORT_DIRECTORY')
 run,decoded,out=map(pathlib.Path,sys.argv[1:]);subprocess.run(['ruby',str(BUNDLE/'closed_guards.rb'),str(run)],check=True);assert not out.exists();out.mkdir();(out/'contactsheets').mkdir()
 d=json.loads((decoded/'decoded.json').read_text());hold=d['hold'];frames=d['frames'];by={f['source_ns']:f for f in frames};depth=sorted(d['depth'],key=lambda r:r['source_ns']);dt=[v['source_ns'] for v in depth]
 requests=[];boxrows=[];views=[];log=(run/'mission.json.mission.log').read_text();observations=collections.defaultdict(list);rejections=collections.defaultdict(list)
 for match in re.finditer(r'Observation source=(\d+)\.(\d{9}) depth_dt_ms=([\d.\-]+) age=([\d.]+)s support=(\d+)/(\d+) map=\(([^)]+)\) id=(\d+) images=(\d+) confirmed=(yes|no)',log):
  sec,ns,delta,age,valid,total,point,id_,images,confirmed=match.groups();observations[int(sec)*10**9+int(ns)].append(dict(depth_dt_ms=float(delta),age_sim_sec=float(age),valid_pixels=int(valid),total_pixels=int(total),map_xyz_m=list(map(float,point.split(','))),id=int(id_),images=int(images),confirmed=confirmed=='yes'))
 for match in re.finditer(r'Localization rejection source=(\d+)\.(\d{9}) reason=([^\s]+(?: [^\n\r]*)?)',log):
  sec,ns,reason=match.groups();rejections[int(sec)*10**9+int(ns)].append(reason)
 for f in frames:
  for index,b in enumerate(f['boxes']):
   row=dict(source_ns=f['source_ns'],box_index=index,real_box=b,raw_RGB_join=f['raw_rgb_join'],raw_array_join=f['raw_array_join'],captured_array_arrival_age_sim_sec=f.get('arrival_latency_sim_sec'),captured_array_age_within_production_limit=isinstance(f.get('arrival_latency_sim_sec'),(int,float)) and math.isfinite(f['arrival_latency_sim_sec']) and 0<=f['arrival_latency_sim_sec']<=5,actual_production_observations_at_source=observations[f['source_ns']],actual_production_rejections_at_source=rejections[f['source_ns']])
   if b['source_ns']!=f['source_ns'] or b['frame']!=f['frame']:row['offline_rejection']='box_header';boxrows.append(row);continue
   row['class_confidence_eligible']=any(h['class_id']=='person' and math.isfinite(h['score']) and .5<=h['score']<=1 for h in b['hypotheses'])
   candidates=[v for v in depth[max(0,bisect.bisect_left(dt,f['source_ns'])-1):bisect.bisect_right(dt,f['source_ns'])+1] if v['frame']==f['frame'] and abs(v['source_ns']-f['source_ns'])<=20_000_000]
   if not candidates:row['offline_rejection']='no recorded depth within20ms';boxrows.append(row);continue
   dep=min(candidates,key=lambda v:abs(v['source_ns']-f['source_ns']));row['matched_depth_source_ns']=dep['source_ns'];row['depth_delta_ns']=dep['source_ns']-f['source_ns'];row['central_support']=central_support(dep,b)
   cameras=[v for v in d['calibration'] if v['source_ns']<=f['source_ns'] and v['frame']==f['frame']]
   if not cameras:row['offline_rejection']='no preceding recorded calibration';boxrows.append(row);continue
   camera=max(cameras,key=lambda v:v['source_ns']);row['calibration_source_ns']=camera['source_ns']
   try:row['source_time_optical_TF']=tf_lookup(d,f['source_ns'],f['frame'])
   except ValueError as e:row['source_time_TF_unverified']=str(e)
   requests.append(dict(source_ns=f['source_ns'],box_index=index,depth=dep,box=b,camera=camera));boxrows.append(row)
 (out/'roi-requests.json').write_text(json.dumps(requests,allow_nan=False)+'\n')
 completed=subprocess.run([str(BUNDLE/'build/roi_replay'),str(out/'roi-requests.json')],capture_output=True,text=True);(out/'roi.stdout').write_text(completed.stdout);(out/'roi.stderr').write_text(completed.stderr);(out/'roi.exit').write_text(str(completed.returncode)+'\n');assert completed.returncode==0
 replay={(x['source_ns'],x['box_index']):x for x in json.loads(completed.stdout)}
 for row in boxrows:
  key=(row['source_ns'],row['box_index']);row['production_CPP_offline_replay']=replay.get(key)
  if key in replay and replay[key].get('offline_projection_usable') and 'source_time_optical_TF' in row:
   t=row['source_time_optical_TF'];p=rotate(t['rotation_xyzw'],replay[key]['optical_point_xyz_m']);row['offline_reprojected_map_xyz_m']=[v+w for v,w in zip(t['translation'],p)];assert all(math.isfinite(x) for x in row['offline_reprojected_map_xyz_m'])
  row['offline_localization_eligible']=bool(row.get('class_confidence_eligible') and row.get('production_CPP_offline_replay',{}).get('offline_projection_usable') and 'source_time_optical_TF' in row)
 for v in hold['views']:
  sources=v['source_stamps'];selected=[by[s] for s in sources if s in by];heading=v['heading'];waypoint=v['waypoint'];name=f'w{waypoint}_h{heading}.png';contactsheets=out/'contactsheets'/name
  contactsheet(selected,run,contactsheets,f'w{waypoint} h{heading} ACTUAL NN BOXES ONLY')
  poses=[]
  for p in v['image_poses']:
   t=p['optical_transform_at_image'];q=quat(t['rotation_xyzw']);assert all(math.isfinite(x) for x in t['translation']);poses.append(dict(source_ns=p['source_ns'],finite_image_time_TF=True,transform=t))
  views.append(dict(waypoint=waypoint,heading=heading,distinct_credited_sources=len(set(sources)),minimum2_sources_observed=len(set(sources))>=2,PPM_frames_at_view=len(selected),original_camera_PPMs_at_view=sum(f.get('saved_by_CameraV5',True) for f in selected),derived_raw_credited_PPMs_at_view=sum(f.get('raw_credited_reconstruction',False) for f in selected),all_credited_raw_header_joins=all(r['raw_source_headers_match'] for r in d['credited_raw_inputs'] if r['source_ns'] in sources),source_stamps=sources,
   logged_source_gates=view_source_checks(v),real_box_count=sum(len(f['boxes']) for f in selected),empty_images=sum(not f['boxes'] for f in selected),confidence_scores=[h['score'] for f in selected for b in f['boxes'] for h in b['hypotheses'] if h['class_id']=='person'],source_time_camera_poses=poses,
   contactsheet=pin(contactsheets) if selected else None,human_visibility_review=dict(status='PENDING_ROOT_VISUAL_REVIEW',body_visible=None,occlusion_description=None,scope='Manual visual notes only; no boxes/goals/depth/localizations generated from annotations.')))
 positives=[f for f in frames if f['boxes']]
 for first in range(0,len(positives),20):contactsheet(positives[first:first+20],run,out/'contactsheets'/f'all-positive-{first//20:03d}.png','ACTUAL NN BOXES ONLY')
 result=dict(configured_pixel_depth_max_m=10.0,scope='Closed validation-only image/realNNbox/ROI/sourceTF reconstruction; not complete coverage or acceptance',source_identity=d['source_identity'],production_parent_source_identity=d['parent_source_identity'],hold_status=hold['status'],actual_post_terminal_stop=d['post_terminal_stop'],actual_capture_driver_exit=(run/'driver.exit').read_text().strip(),views=views,
  complete_normal74_592_source_cohort_observed=hold['status']=='completed' and len(views)==592 and all(sum(v['heading']==i for v in views)==74 for i in range(8)) and all(v['minimum2_sources_observed'] and v['all_credited_raw_header_joins'] and v['logged_source_gates']['logged_source_pose_and_timing_checks_pass'] for v in views),saved_processed_PPM_arrays=sum(f.get('saved_by_CameraV5',True) for f in frames),saved_empty_PPM_arrays=sum(not f['boxes'] and f.get('saved_by_CameraV5',True) for f in frames),saved_nonempty_PPM_arrays=sum(bool(f['boxes']) and f.get('saved_by_CameraV5',True) for f in frames),derived_raw_credited_PPMs=sum(f.get('raw_credited_reconstruction',False) for f in frames),all_captured_real_boxes=len(boxrows),
  all_raw_RGB_joins_verified=all(f['raw_rgb_join'] for f in frames),all_raw_array_joins_verified=all(f['raw_array_join'] for f in frames),credited_sources_missing_saved_PPM=d['credited_sources_missing_saved_PPM'],
  actual_production_observations=[dict(source_ns=k,records=v) for k,v in sorted(observations.items())],actual_production_rejections=[dict(source_ns=k,reasons=v) for k,v in sorted(rejections.items())],
  real_box_records=boxrows,input_artifacts=d['input_artifacts']+[pin(decoded/'decoded.json'),pin(__file__),pin(BUNDLE/'build/roi_replay'),pin(BUNDLE/'parent/perception.cpp'),pin(BUNDLE/'parent/include/search/perception.hpp')],
  E7_pass_claimed=False,recognition_reliability_pass_claimed=False,production_person_accuracy_pass_claimed=False,
  limitations=['Offline raw-bag availability is not proof that a packet existed in Search history at its decision; actual observation/rejection logs remain separate authority.',
  'All actual arrays and real NN boxes retained; no manual body annotation is used as a detector box or localization input. Array-observer arrival age is separate from Search decision age.',
  'The exact production C++ depth/project functions are replayed on recorded real NN boxes. Support diagnostics count invalid depths separately; diagnostic max_depth_m explicitly10 matches the current node; support, match, confidence and age criteria unchanged.',
  'Same-source multiple boxes/production observations are grouped, not arbitrarily assigned when ambiguous.',
  'TF uses recorded source brackets; no latest or extrapolation. Map/odom may be future-dated, other dynamic edges require50ms brackets.',
  'Manual visibility/occlusion review is pending. Finite source fixtures do not resolve all neighboring cells/yaws or complete E7.'])
 (out/'analysis.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps({k:result[k] for k in ['hold_status','saved_processed_PPM_arrays','saved_empty_PPM_arrays','saved_nonempty_PPM_arrays','all_captured_real_boxes','all_raw_RGB_joins_verified','all_raw_array_joins_verified','E7_pass_claimed']}))

if __name__=='__main__':main()
