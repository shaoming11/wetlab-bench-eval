from pathlib import Path
import sys,json,math
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
PIPE=ROOT/'resources/pipeline'
sys.path.insert(0,str(PIPE))
from wetlab_verify import schema,arm,geom
from wetlab_verify.stage1 import Replay,load_traj
SUB=PIPE/'work/rollouts/run1/workspace/submission'
lib=schema.Library(PIPE/'task/library',PIPE/'work/meshcache')
sub=schema.load_submission(SUB,lib,PIPE/'work/meshcache');arms=arm.Arms(sub);traj=load_traj(sub,[]);rp=Replay(sub,arms,traj)
I=sub.instances;delta={k:np.eye(4) for k in I};held={};riding={j:name for name,m in sub.assembly['mechanisms'].items() for j in m['moving']};located={r['part']:r['locating_part'] for r in sub.located}
while True:
 add={j:riding[p] for j,p in located.items() if j not in riding and p in riding and j in I and I[j].category=='labware'}
 if not add:break
 riding.update(add)
# Exact rigid transforms from exported trajectories; event-only replay suffices because endpoint velocity is zero.
def hand(a,s,t):
 rr=traj[(s,a)];q=np.array([np.interp(t,rr[:,0],rr[:,j]) for j in range(1,7)]);b,_=arms.fk(q);return arms.base_T[a]@b['gripper']
