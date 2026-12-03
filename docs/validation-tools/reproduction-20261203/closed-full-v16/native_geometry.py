"""Byte-exact reused NativeV2 interpolation class; no fixture handling/ROS APIs."""
import bisect,hashlib,json,math
from analyze import quat,slerp
def yaw(q):
 x,y,z,w=q;return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
class Native:
 def __init__(self,path,meta,identity):
  data=path.read_bytes();self.meta=json.loads(meta.read_text())
  assert self.meta['collector_protocol_version']==2 and self.meta['recording_checks_pass'] is True
  assert self.meta['source_context_identity']==identity and len(data)==self.meta['output_bytes']
  assert hashlib.sha256(data).hexdigest()==self.meta['output_sha256']
  self.rows=[]
  for line in data.splitlines():
   r=json.loads(line);p=[v for v in r['pose'] if v['name']=='turtlebot4'];assert len(p)==1
   p=p[0];assert p['id']==self.meta['native_root_id'];t=int(r['header']['stamp']['sec'])*10**9+int(r['header']['stamp'].get('nsec',0))
   xyz=[p['position'].get(k,0.) for k in ['x','y','z']];q=quat([p['orientation'].get(k,0.) for k in ['x','y','z','w']]);assert all(math.isfinite(v) for v in xyz)
   assert not self.rows or t>self.rows[-1][0];self.rows.append((t,xyz,q))
  assert len(self.rows)==self.meta['recorded_samples']
  self.ts=[r[0] for r in self.rows]
 def at(self,t):
  i=bisect.bisect_left(self.ts,t)
  if i==len(self.ts):raise ValueError('after_native_recording')
  b=self.rows[i];a=b if b[0]==t else self.rows[i-1] if i else None
  if a is None:raise ValueError('before_native_recording')
  if max(t-a[0],b[0]-t)>50_000_000:raise ValueError('native_brackets_wider_than50ms')
  f=0 if a[0]==b[0] else (t-a[0])/(b[0]-a[0]);return ([v+(w-v)*f for v,w in zip(a[1],b[1])],slerp(a[2],b[2],f),[a[0],b[0]])
