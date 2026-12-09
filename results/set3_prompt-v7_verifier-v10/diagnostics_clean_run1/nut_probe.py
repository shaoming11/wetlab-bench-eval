from pathlib import Path
import sys,json,math
import numpy as np
BASE=Path(__file__).resolve().parents[3]
CTX=BASE/'resources/pipeline/platform/_verifier_ctx';OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(CTX))
from wetlab_verify import schema,geom,joints,arm,access,stage2
from wetlab_verify.world import Order,TableObstacle
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
SUB=BASE/'resources/final_evaluation_v4/run1/workspace_at_grading/submission'
LIB=CTX/'task/library';lib=schema.Library(LIB,OUT/'meshcache');sub=schema.load_submission(SUB,lib,OUT/'meshcache');I=sub.instances;arms=arm.Arms(sub);order=Order(sub,extra_ids=['arm:'+x for x in arms.names]);armobs={'arm:'+n:arms.base_obstacle(n) for n in arms.names};table=TableObstacle();rows={r['id']:r for r in sub.fasteners}
def shape(path):
 rd=STEPControl_Reader();assert rd.ReadFile(str(path))==1;rd.TransferRoots();return rd.OneShape()
def tf(sh,T):
 tr=gp_Trsf();tr.SetValues(*np.asarray(T)[:3,:].ravel());return BRepBuilderAPI_Transform(sh,tr,True).Shape()
def volume(s):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(s,p);return p.Mass()
def common(a,b):return volume(BRepAlgoAPI_Common(a,b).Shape())
def world(i):
 x=I[i];p=SUB/'parts'/f'{x.part}.step' if x.category=='printed' else LIB/next(f for f in x.info['files'] if f.endswith('.step'))
 return tf(shape(p),x.T)
def obs(sid):
 ids,bench=order.before(sid);r=[I[x] if x in I else armobs[x] for x in ids if (x in I and I[x].category!='labware') or x in armobs]
 return r+([table] if bench else [])
results=[]
for sid in ['feed_ear_0','feed_ear_1']:
 sg=joints.screw_geo(I[sid]);nut=I[rows[sid]['receiver']];others=[o for o in obs(sid) if o.id!=nut.id];result=dict(screw=sid,nut=nut.id,declared_mode=rows[sid]['nut_retention'],nut_transform=nut.T.tolist(),screw_geometry={k:(v.tolist() if hasattr(v,'tolist') else v) for k,v in sg.items()},driver=stage2.driver_test(sg,nut,lib,others,{}),pocket=stage2.pocket_test(nut,others),pliers=stage2.pliers_test(sg,nut,lib,others,{}))
 af=float(nut.info['across_flats']);key,tool=access.driver_for(lib,af);toolshape=shape(LIB/tool['files'][0]);p,z,lo,hi=joints.receiver_axis(nut);a,b=p+lo*z,p+hi*z;face=a if (a-sg['seat'])@sg['dir']<(b-sg['seat'])@sg['dir'] else b;poses=[]
 for pull in [.3,5,10,15,20]:
  T=geom.frame_from_z(face+sg['dir']*pull,sg['dir']);posed=tf(toolshape,T);cs=[]
  for blocker in ['feeder_shell','feed_screw','feed_motor']:
   if blocker in I and blocker in [o.id for o in others]:
    v=common(posed,world(blocker));cs.append(dict(blocker=blocker,exact_step_common_mm3=v))
  poses.append(dict(pull_mm=pull,tool_transform=T.tolist(),overlaps=cs))
 result['driver_exact_step_poses']=poses;result['installed_before']=[o.id for o in others];results.append(result)
assert all(not r['driver']['passed'] for r in results)
assert all(any(o['exact_step_common_mm3']>1 for o in r['driver_exact_step_poses'][0]['overlaps']) for r in results)
(OUT/'nut_probe.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
