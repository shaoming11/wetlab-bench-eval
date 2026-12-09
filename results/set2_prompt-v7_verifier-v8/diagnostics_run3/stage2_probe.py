from pathlib import Path
import json,sys,math
import numpy as np
BASE=Path(__file__).resolve().parents[3]
PIPE=BASE/'resources/pipeline';OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(PIPE))
from wetlab_verify import schema,geom,joints,arm,access,stage2
from wetlab_verify.world import Order
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
SUB=BASE/'resources/final_evaluation_v2/run3/workspace/submission'
lib=schema.Library(PIPE/'task/library',OUT/'meshcache');sub=schema.load_submission(SUB,lib,OUT/'meshcache');I=sub.instances;arms=arm.Arms(sub);order=Order(sub,extra_ids=['arm:'+x for x in arms.names])
def shape(path):
 rd=STEPControl_Reader();assert rd.ReadFile(str(path))==1;rd.TransferRoots();return rd.OneShape()
def tf(sh,T):
 q=gp_Trsf();q.SetValues(*np.asarray(T)[:3,:].ravel());return BRepBuilderAPI_Transform(sh,q,True).Shape()
def vol(sh):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(sh,p);return p.Mass()
def common(a,b):return vol(BRepAlgoAPI_Common(a,b).Shape())
cache={}
def world(i):
 if i not in cache:
  x=I[i];p=SUB/'parts'/f'{x.part}.step' if x.category=='printed' else PIPE/'task/library'/next(f for f in x.info['files'] if f.endswith('.step'))
  cache[i]=tf(shape(p),x.T)
 return cache[i]
rows={r['id']:r for r in sub.fasteners};result={'thread':[],'insertion':[],'tools':[]}
for sid in ['pourer_foot0','pourer_foot1']:
 s=I[sid];rec=I[rows[sid]['receiver']];sg=joints.screw_geo(s);p,z,lo,hi=joints.receiver_axis(rec);a=joints.axial_overlap(sg,p,z,lo,hi)
 result['thread'].append(dict(id=sid,screw_part=s.part,receiver_part=rec.part,screw_seat=sg['seat'].tolist(),screw_tip=sg['tip'].tolist(),nut_axial_world=[(p+z*lo).tolist(),(p+z*hi).tolist()],nut_height=hi-lo,**{k:float(v) if np.isscalar(v) else list(v) for k,v in a.items()}))
for iid,block,off in [('auger_rotor','auger_head',2.),('auger_servo','auger_head',1.),('auger_post','carousel_deck',40.)]:
 d=order.insert_dir.get(iid,np.array([0.,0.,-1.]));baseline=common(world(iid),world(block));shift=geom.translation(-d*off);v=common(tf(world(iid),shift),world(block))
 result['insertion'].append(dict(part=iid,blocker=block,offset_mm=off,insert_direction=d.tolist(),exact_step_final_overlap_mm3=baseline,exact_step_shifted_overlap_mm3=v,new_overlap_mm3=v-baseline))
for sid,block in [('auger_hub0','auger_head'),('auger_hub1','auger_head'),('auger_hub2','auger_head'),('auger_hub3','auger_head'),('scale1','scale_pan'),('scale2','scale_pan'),('stage2','stage_cradle')]:
 sg=joints.screw_geo(I[sid]);key,tool=access.key_for(lib,sg['key']);keyshape=shape(PIPE/'task/library'/tool['files'][0]);v=[]
 for end in ['short','long']:
  for angle in [0,90]:
   T=access.key_pose(sg,tool,end,math.radians(angle));v.append(dict(end=end,angle_deg=angle,seated_step_common_mm3=common(tf(keyshape,T),world(block))))
 result['tools'].append(dict(id=sid,blocker=block,common_volumes=v))
# Obtain an actual free seated short-leg orientation for stage2 and check the withdrawal collision in STEP.
sid='stage2';sg=joints.screw_geo(I[sid]);key,tool=access.key_for(lib,sg['key']);bvh=geom.fcl_bvh(lib.tool_mesh(key));ids,bench=order.before(sid);obs=[I[x] for x in ids if x in I and I[x].category!='labware'];free,near,blockers=access.swing_scan(sg,tool,bvh,'short',obs);wins=sorted(access.windows(free),key=lambda w:-w[1]);st,ln=wins[0];theta=math.radians(((st+.5*ln)%len(free))*.5);keyshape=shape(PIPE/'task/library'/tool['files'][0]);w=[]
for off in [0,1,2,3,4,5]:w.append(dict(pull_mm=off,exact_step_overlap_mm3=common(tf(keyshape,access.key_pose(sg,tool,'short',theta,pull=off)),world('stage_cradle'))))
result['stage2_withdrawal']=dict(angle_deg=math.degrees(theta),seated_max_swing_deg=ln*.5,pulls=w)
assert all(abs(x['overlap']-4.9)<1e-8 and abs(x['protrusion']+.1)<1e-8 for x in result['thread'])
assert all(x['new_overlap_mm3']>2 for x in result['insertion'])
assert result['stage2_withdrawal']['pulls'][0]['exact_step_overlap_mm3']==0
assert result['stage2_withdrawal']['pulls'][3]['exact_step_overlap_mm3']>7
(OUT/'stage2_probe.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
