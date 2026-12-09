"""Diagnose declared pour windows with the existing replay state machine.

No score is recomputed. Collision meshes are omitted from this diagnostic
instance; event/mechanism/held-object transformations and rim measurements are
unchanged. Timeline keeps all pour samples and the event-adjacent states.
"""
import json,sys
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
PIPE=D.parents[1]/"pipeline"
sys.path.insert(0,str(PIPE))
from wetlab_verify import schema,geom,arm,stage1
S=D.parent/"run1/workspace/submission"
lib=schema.Library(PIPE/"task/library",D/"cache_pour_window")
sub=schema.load_submission(S,lib,D/"cache_pour_window")
arms=arm.Arms(sub)
traj={(s,a):np.loadtxt(S/"trajectories"/f"{s}_{a}.csv",delimiter=",",skiprows=1) for s in schema.STEPS for a in arms.names}
rp=stage1.Replay(sub,arms,traj)
windows=[]
for e in sub.process['events']:
 if e['type']=='pour_start':
  end=next(x for x in sub.process['events'] if x['type']=='pour_end' and x['step']==e['step'] and x['object']==e['object'])
  windows.append(dict(step=e['step'],object=e['object'],target=e['target'],start_s=e['t'],end_s=end['t']))
orig_timeline=rp.timeline
state={}
def timeline(dt=stage1.CHECK_DT):
 for s,t,qs in orig_timeline(dt):
  adjacent=any(e['step']==s and abs(t-e['t'])<=dt+1e-8 for e in sub.process['events'])
  window=next((w for w in windows if w['step']==s and w['start_s']-1e-8<=t<=w['end_s']+1e-8),None)
  mechanism=any(m['step']==s and (abs(t-m['t0'])<=dt+1e-8 or abs(t-m['t1'])<=dt+1e-8) for m in sub.process['mechanisms'])
  last=traj[(s,arms.names[0])][-1,0]
  if adjacent or window or mechanism or t==0 or abs(t-last)<1e-8:
   state.update(step=s,time_s=t)
   yield s,t,qs
rp.timeline=timeline
orig_measure=rp.pour_measure
measurements=[]
snapshots={}
def measure(oid,delta,target):
 margin,tilt=orig_measure(oid,delta,target)
 measurements.append(dict(**state,object_id=oid,target_id=target,lip_margin_mm=margin,tilt_deg=tilt,eligible=stage1.lip_is_measured(tilt)))
 snapshots.setdefault((state['step'],oid),(state['time_s'],{k:v.copy() for k,v in delta.items()},target))
 return margin,tilt
rp.pour_measure=measure
rp.pieces={a:[] for a in arms.names}
res=rp.run(clearance=False,dt=stage1.CHECK_DT)
summary=[]
for w in windows:
 rows=[r for r in measurements if r['step']==w['step'] and r['object_id']==sub.process['objects'][w['object']]]
 summary.append(dict(**w,source_exists=sub.process['objects'][w['object']] in sub.instances,target_exists=sub.process['objects'][w['target']] in sub.instances,
                     samples=len(rows),minimum_actual_margin_mm=min(r['lip_margin_mm'] for r in rows),maximum_actual_margin_mm=max(r['lip_margin_mm'] for r in rows),
                     minimum_tilt_deg=min(r['tilt_deg'] for r in rows),maximum_tilt_deg=max(r['tilt_deg'] for r in rows),eligible_samples=sum(r['eligible'] for r in rows)))
ramps=[]
for w in windows:
 oid=sub.process['objects'][w['object']]
 ts,delta,target=snapshots[(w['step'],oid)]
 data=traj[(w['step'],'pourer')]
 def G(t):
  q=np.array([np.interp(t,data[:,0],data[:,j+1]) for j in range(6)])
  return arms.base_T['pourer']@arms.fk(q)[0]['gripper']
 rel=np.linalg.inv(G(ts))@delta[oid]
 grasp=next(e for e in sub.process['events'] if e['step']==w['step'] and e['type']=='grasp' and e['object']==w['object'] and e['arm']=='pourer')
 rows=[]
 for t in data[:,0]:
  if t<grasp['t']-1e-9 or t>w['start_s']+1e-9:continue
  changed=dict(delta);changed[oid]=G(t)@rel
  margin,tilt=orig_measure(oid,changed,target)
  rows.append(dict(time_s=float(t),tilt_deg=tilt,lip_margin_mm=margin))
 last_level=max((r['time_s'] for r in rows if r['tilt_deg']<=.5),default=grasp['t'])
 tipped=[r for r in rows if r['time_s']>=last_level and 1<=r['tilt_deg']<=80]
 ramps.append(dict(step=w['step'],object=w['object'],last_level_time_s=last_level,samples_1_to_80=len(tipped),minimum_lip_margin_1_to_80_mm=min((r['lip_margin_mm'] for r in tipped),default=None),rows=tipped))
out=dict(method=__doc__,windows=summary,preceding_tipping_ramps=ramps,original_checker_pour_rows=res['pour'],measurements=measurements)
(D/'pour_window_probe.json').write_text(json.dumps(out,indent=2)+"\n")
print(json.dumps({k:([{x:y for x,y in r.items() if x!='rows'} for r in v] if k=='preceding_tipping_ramps' else v) for k,v in out.items() if k!='measurements'},indent=2))
