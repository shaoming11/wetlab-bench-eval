"""Replay event/rigid transforms only; compare frozen pour metric to solver's circular rim test."""
import sys,json,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import schema,geom,arm,stage1
WS=PIPE/'work/rollouts/run2/workspace'
D=Path(__file__).parent
lib=schema.Library(WS/'library',D/'cache');sub=schema.load_submission(WS/'submission',lib,D/'cache');arms=arm.Arms(sub)
I=sub.instances;delta={i:np.eye(4) for i in I};held={};riding={};located={x['part']:x['locating_part'] for x in sub.located}
for mn,md in sub.assembly['mechanisms'].items():
 for i in md['moving']:riding[i]=mn
for _ in range(5):
 for i,lp in located.items():
  if i not in riding and lp in riding and i in I and I[i].category=='labware':riding[i]=riding[lp]
mechs=sub.process['mechanisms'];done=set();applied={};active={};stats={};minimum=None;all_measures=[]
for s in ['s1','s2','s3']:
 rr={a:np.loadtxt(WS/'submission/trajectories'/f'{s}_{a}.csv',delimiter=',',skiprows=1) for a in arms.names}
 for idx,t in enumerate(rr['pourer'][:,0]):
  for j,mc in enumerate(mechs):
   if mc['step']!=s:continue
   md=sub.assembly['mechanisms'][mc['name']];f=float(np.clip((t-mc['t0'])/(mc['t1']-mc['t0']),0,1));inc=(f-applied.get(j,0))*mc['delta'];applied[j]=f
   if inc:
    ax=np.array(md['axis_dir']);p=np.array(md['axis_point']);tm=geom.translation(p)@geom.rot_axis(ax,math.radians(inc))@geom.translation(-p) if md['type']=='revolute' else geom.translation(ax/np.linalg.norm(ax)*inc)
    for i,mn in riding.items():
     if mn==mc['name'] and i in delta and not any(h[0]==i for h in held.values()):delta[i]=tm@delta[i]
  gb={a:arms.base_T[a]@arms.fk(rr[a][idx,1:])[0]['gripper'] for a in arms.names}
  for j,e in enumerate(sub.process['events']):
   if j in done or e['step']!=s or e['t']>t+1e-9:continue
   done.add(j);a=e['arm'];oid=e['object']
   if e['type']=='grasp':held[a]=(oid,np.linalg.inv(gb[a])@delta[oid]);riding[oid]=None
   elif e['type']=='release':held.pop(a);riding[oid]=riding.get(e.get('seat'))
   elif e['type']=='pour_start':active[a]=e['target']
   elif e['type']=='pour_end':active.pop(a,None)
  for a,(oid,rel) in held.items():delta[oid]=gb[a]@rel
  for a,target in active.items():
   oid=held[a][0];mrg,tilt=stage1.Replay.pour_measure(SimpleNamespace(I=I),oid,delta,target);all_measures.append(dict(t=float(t),tilt=tilt,margin=mrg))
   tw=delta[oid]@I[oid].T;up=tw[:3,2];rim=tw[:3,3]+74*up;low=-np.eye(3)[2]+up*up[2]
   if np.linalg.norm(low)>1e-4:
    lip=rim+28*low/np.linalg.norm(low);tar=(delta[target]@I[target].T)[:3,3];err=np.linalg.norm((lip-tar)[:2])
    stats.setdefault(s,[]).append(dict(t=round(float(t),4),tilt=tilt,verifier_margin=mrg,solver_horizontal_error=err,solver_circle_lip=lip.tolist(),target_origin=tar.tolist()))
   if tilt<=80 and (minimum is None or mrg<minimum['verifier_margin']):minimum=dict(t=round(float(t),4),tilt=tilt,verifier_margin=mrg,source_pose=tw.tolist(),target_pose=(delta[target]@I[target].T).tolist(),low_norm=float(np.linalg.norm(low)))
print(json.dumps({'margin_min_by_tilt_floor':{str(floor):min((x['margin'] for x in all_measures if floor<x['tilt']<=80),default=None) for floor in [0,.001,.01,.1,1,5,10]},'negative_samples':sum(x['margin']<0 for x in all_measures if x['tilt']<=80),'worst_under_80deg':minimum,'solver_max_error':max(x['solver_horizontal_error'] for x in stats['s3']),'rim_local_details':{n:dict(bounds=I[n].local_mesh.bounds.tolist(),top_bbox=((I[n].local_mesh.vertices[I[n].local_mesh.vertices[:,2]>I[n].local_mesh.bounds[1,2]-.5,:2].min(0)+I[n].local_mesh.vertices[I[n].local_mesh.vertices[:,2]>I[n].local_mesh.bounds[1,2]-.5,:2].max(0))/2).tolist()) for n in ['developer','P1']}},indent=2))
(D/'pour_samples.json').write_text(json.dumps(stats,indent=2))
assert minimum['verifier_margin']<0,'Expected frozen grader to flag s3 lip margin'
