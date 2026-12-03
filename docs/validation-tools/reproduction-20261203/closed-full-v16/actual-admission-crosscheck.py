#!/usr/bin/env python3
"""Closed-file corroboration of actual Search log admissions; never drives ROS."""
import bisect, collections, hashlib, json, math, sys, subprocess
from pathlib import Path
TOOLS=Path(__file__).resolve().parent
if len(sys.argv)!=3:raise SystemExit('actual-admission-crosscheck.py CLOSED_RUN CLOSED_ANALYSIS')
RUN=Path(sys.argv[1]);B=Path(sys.argv[2]);subprocess.run(['ruby',str(TOOLS/'closed_guards.rb'),str(RUN)],check=True,stdout=subprocess.DEVNULL)
A=json.loads((B/'report/analysis.json').read_text());D=json.loads((B/'decoded/decoded.json').read_text())
LIMIT=math.sqrt(3)*0.0005+1e-9
arrays=collections.defaultdict(list)
for x in D['raw_detection_arrays']: arrays[x['source_ns']].append(x)
frames={x['source_ns']:x for x in D['frames']}
depths={x['source_ns']:x for x in D['depth']}
boxes=collections.defaultdict(list)
for x in A['real_box_records']: boxes[x['source_ns']].append(x)
actual=collections.defaultdict(list)
for x in A['actual_production_observations']: actual[x['source_ns']].extend(x['records'])
odom=sorted(D['odometry'],key=lambda x:x['source_ns']);ots=[x['source_ns'] for x in odom]
errors=[];pairs=[];rej=[]
def samebox(a,b):
 return all(a[k]==b[k] for k in ['center_x','center_y','size_x','size_y','source_ns','frame','hypotheses'])
def eligible_inner(r,o):
 n=r['source_ns']; f=frames.get(n); dep=depths.get(r['matched_depth_source_ns']); tf=r['source_time_optical_TF']; cpp=r['production_CPP_offline_replay']
 raw=any(x['source_ns']==n and x['frame']==r['real_box']['frame'] and r['box_index']<len(x['boxes']) and samebox(x['boxes'][r['box_index']],r['real_box']) for x in arrays[n])
 header=bool(f and dep and f['exact_header_match'] and f['raw_rgb_join'] and f['raw_array_join'] and f['source_ns']==f['array_source_ns']==n and f['frame']==f['array_frame']==dep['frame']==r['real_box']['frame'])
 cap=bool(cpp['offline_depth_usable'] and cpp['offline_projection_usable'] and 0.3<=cpp['median_depth_m']<=10.0 and cpp['valid_pixels']>=25 and cpp['valid_fraction']>=.25)
 depth=bool(dep and abs(n-dep['source_ns'])<=20_000_000 and abs(o['depth_dt_ms']-abs(n-dep['source_ns'])/1e6)<1e-6 and o['valid_pixels']==cpp['valid_pixels'] and o['total_pixels']==cpp['total_pixels'])
 source_tf=bool(tf and tf['source_ns']==n and tf['root_frame']=='map' and tf['latest_or_extrapolation_used'] is False)
 dist=math.dist(o['map_xyz_m'],r['offline_reprojected_map_xyz_m'])
 finite=all(math.isfinite(v) for v in o['map_xyz_m']+r['offline_reprojected_map_xyz_m'])
 return raw and header and cap and depth and source_tf and finite and dist<=LIMIT,dist
def eligible(r,o):
 try:return eligible_inner(r,o)
 except (KeyError,TypeError,ValueError):return False,float('inf')
for n,obs in sorted(actual.items()):
 rs=boxes[n]; edges=[]
 for o in obs: edges.append([(i,dist) for i,r in enumerate(rs) for ok,dist in [eligible(r,o)] if ok])
 assigned={}
 def visit(k,seen):
  for i,dist in edges[k]:
   if i in seen: continue
   seen.add(i)
   if i not in assigned or visit(assigned[i],seen): assigned[i]=k; return True
  return False
 if not all(visit(k,set()) for k in range(len(obs))): errors.append({'source_ns':n,'reason':'no_one_to_one_real_box_depth_TF_CPP_map_match','observations':len(obs),'real_boxes':len(rs)});continue
 for i,k in sorted(assigned.items()):
  o=obs[k];r=rs[i];distance=math.dist(o['map_xyz_m'],r['offline_reprojected_map_xyz_m']);j=bisect.bisect_left(ots,n);near=min(odom[max(0,j-1):min(len(odom),j+1)],key=lambda x:abs(x['source_ns']-n)) if odom else {'source_ns':0,'linear_velocity_xyz':[0,0,0],'angular_velocity_xyz':[0,0,0]}
  pairs.append({'source_ns':n,'box_index':r['box_index'],'id':o['id'],'distinct_image_count':o['images'],'rounded_logged_map_difference_m':distance,'depth_delta_ns':abs(n-r['matched_depth_source_ns']),'valid_pixels':o['valid_pixels'],'total_pixels':o['total_pixels'],'nearest_odom_delta_ns':abs(n-near['source_ns']),'observed_nearest_linear_speed_mps':math.hypot(*near['linear_velocity_xyz'][:2]),'observed_nearest_yaw_speed_radps':abs(near['angular_velocity_xyz'][2])})
for r in A['real_box_records']:
 if r['actual_production_rejections_at_source']:
  rej.append({'source_ns':r['source_ns'],'box_index':r['box_index'],'reasons':r['actual_production_rejections_at_source'],'actual_admissions_at_source':len(actual[r['source_ns']]),'offline_eligible_does_not_override_actual_rejection':r['offline_localization_eligible']})
report={'scope':'CLOSED full74 actual source-log actual-production-admission corroboration; offline eligibility never counts as production admission or reconstructs internal Search input availability. No injected-F4/dropout or marker-reset/reconnect acceptance inferred.', 'source_identity':'9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82','raw_depth_cap_m':10.0,'logged_map_rounding_euclidean_tolerance_m':LIMIT,'actual_logged_admissions':sum(map(len,actual.values())),'matched_one_to_one_admissions':len(pairs),'distinct_admitted_source_images':len([n for n,x in actual.items() if x]),'all_actual_admissions_have_real_NN_same_image_headers_timestamp_matched_depth_CPP_cap10_and_image_time_TF':bool(pairs and not errors and len(pairs)==sum(map(len,actual.values()))),'maximum_logged_vs_raw_CPP_map_difference_m':max((x['rounded_logged_map_difference_m'] for x in pairs),default=None),'maximum_depth_delta_ns':max((x['depth_delta_ns'] for x in pairs),default=None),'moving_admissions_observed_nearest_odom_within50ms':sum(x['nearest_odom_delta_ns']<=50_000_000 and (x['observed_nearest_linear_speed_mps']>.02 or x['observed_nearest_yaw_speed_radps']>.03) for x in pairs),'actual_rejected_real_box_sources':rej,'rejected_real_boxes_credited_as_admissions_by_this_review':0,'errors':errors,'pairs':pairs,'limitations':['Only actual logged admissions in this closed trace; not all future inputs.','Recorded receipt times do not prove exact internal Search delivery availability.','HistoryV2 original flags and representative1800wall scope are preserved; no full-mission B3 proof inferred.','No forced coordinate-match assigned to rejected boxes; no F4 injected-fault acceptance.','No raw DELETEALL/new late-subscriber marker-reset or reconnect proof asserted.']}
(B/'actual-admission-crosscheck.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ['pairs','actual_rejected_real_box_sources','limitations']},indent=2))
raise SystemExit(0 if report['all_actual_admissions_have_real_NN_same_image_headers_timestamp_matched_depth_CPP_cap10_and_image_time_TF'] else 1)
