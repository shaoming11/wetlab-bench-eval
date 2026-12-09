exec(open(__file__.replace('robust_pour_probe.py','setup.py')).read())
from wetlab_verify.stage1 import ROBUST_SEED,ROBUST_XY_MM,ROBUST_YAW_DEG
rp.pieces={a:[] for a in arms.names};rp.lo0[:]=1e12;rp.hi0[:]=1e12+1
origtime=rp.timeline;origmeasure=rp.pour_measure;records=[];rows=[]
def timeline(dt):
 for s,t,q in origtime(dt):
  rp.current=(s,t)
  yield s,t,q
def measure(oid,delta,target):
 margin,tilt=origmeasure(oid,delta,target)
 if tilt<=80+1e-9:rows.append(dict(step=rp.current[0],t=rp.current[1],object=oid,target=target,margin=margin,tilt=tilt))
 return margin,tilt
rp.timeline=timeline;rp.pour_measure=measure;rng=np.random.default_rng(ROBUST_SEED)
for k in range(3):
 bd={}
 for a in arms.names:
  dx,dy=rng.uniform(-ROBUST_XY_MM,ROBUST_XY_MM,2)+rng.uniform(-ROBUST_XY_MM,ROBUST_XY_MM,2);yaw=math.radians(rng.uniform(-ROBUST_YAW_DEG,ROBUST_YAW_DEG)+rng.uniform(-ROBUST_YAW_DEG,ROBUST_YAW_DEG));p=arms.base_T[a][:3,3];bd[a]=geom.translation([dx,dy,0])@geom.translation(p)@geom.rot_axis([0,0,1],yaw)@geom.translation(-p)
 rows=[];out=rp.run(base_delta=bd,clearance=False,dt=.1)
 records.append(dict(seed_replay=k,worst=min(rows,key=lambda x:x['margin']),minimum_margin_after_1deg=min(x['margin'] for x in rows if x['tilt']>=1),negative_samples=[x for x in rows if x['margin']<0]))
print(json.dumps(records,indent=2));(Path(__file__).parent/'robust_pour_probe.json').write_text(json.dumps(records,indent=2))
