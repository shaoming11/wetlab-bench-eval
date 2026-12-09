"""Reproduce a run3 collision directly from final CSVs and exact STEP solids. No submission changes."""
import sys, json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
PIPE=ROOT/'pipeline'
sys.path.insert(0,str(PIPE))
from wetlab_verify import schema, geom, arm
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
D=Path(__file__).parent
S=D.parent/'run3/workspace/submission'
lib=schema.Library(PIPE/'task/library',D/'cache_motion')
sub=schema.load_submission(S,lib,D/'cache_motion')
arms=arm.Arms(sub)
def q(step,t):
    a=np.loadtxt(S/'trajectories'/f'{step}_pourer.csv',delimiter=',',skiprows=1)
    return np.array([np.interp(t,a[:,0],a[:,j+1]) for j in range(6)])
def g(step,t):
    return arms.base_T['pourer']@arms.fk(q(step,t))[0]['gripper']
# Developer is picked up and returned in s3; it is not on a moving mechanism.
delta=g('s3',36.46)@np.linalg.inv(g('s3',7.98))
inst=sub.instances['developer_cup']
target_mesh=geom.transformed(inst.mesh,delta)
target_obj=geom.fcl_obj(geom.fcl_bvh(target_mesh))
step_path=next(f for f in lib.parts[inst.part]['files'] if f.endswith('.step'))
target_solid=geom.shape_transformed(geom.read_step(lib.root/step_path),delta@inst.T)
fixed=geom.read_step(S/'parts/fixed_jaw.step')
rows=[]
for t in [3.8,3.98,4.0,4.2,4.5]:
    T=g('s6',t)
    mesh=geom.transformed(geom.load_mesh_cached(S/'parts/fixed_jaw.step',D/'cache_motion'),T)
    dist,p1,p2=geom.fcl_distance(geom.fcl_obj(geom.fcl_bvh(mesh)),target_obj)
    solid=geom.shape_transformed(fixed,T)
    exact=BRepExtrema_DistShapeShape(solid,target_solid)
    common=BRepAlgoAPI_Common(solid,target_solid);common.Build()
    rows.append(dict(time_s=t,mesh_distance_mm=float(dist),exact_distance_mm=float(exact.Value()),exact_common_mm3=geom.shape_volume(common.Shape())))
report=dict(developer_displacement_max_abs=float(np.max(np.abs(delta-np.eye(4)))),samples=rows)
out=json.dumps(report,indent=2)
(D/'motion_probe.json').write_text(out+'\n');print(out)
assert rows[1]['mesh_distance_mm']<3, 'Did not reproduce the reported clearance failure'
assert rows[1]['exact_common_mm3']>1e-3, 'Exact STEP does not establish penetration at reported time'
