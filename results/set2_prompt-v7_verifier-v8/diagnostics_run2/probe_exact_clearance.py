"""Exact STEP distance at the reported nominal sample, independent of FCL tessellation."""
import json,sys,numpy as np
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import geom,schema,arm
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Trsf
S=ROOT/'final_evaluation_v2/run2/workspace/submission';L=schema.Library(PIPE/'task/library',Path(__file__).parent/'cache');sub=schema.load_submission(S,L,Path(__file__).parent/'cache');a=arm.Arms(sub)
def gb(step,t):
 rr=np.loadtxt(S/'trajectories'/f'{step}_pourer.csv',delimiter=',',skiprows=1);q=rr[int(round(t*50)),1:];return a.base_T['pourer']@a.fk(q)[0]['gripper']
ev=sub.process['events'];grasp=next(x for x in ev if x['step']=='s3' and x['type']=='grasp');release=next(x for x in ev if x['step']=='s3' and x['type']=='release');dev=gb('s3',release['t']-.02)@np.linalg.inv(gb('s3',grasp['t']))@sub.instances['developer'].T
rr=np.loadtxt(S/'trajectories/s6_pourer.csv',delimiter=',',skiprows=1);q=rr[int(round(5.3*50)),1:];body=a.fk(q)[0]['moving_jaw_so101_v1'];jaw=next(x for x in sub.assembly['arms']['pourer']['jaws'] if x['link']=='moving_jaw');jawT=a.base_T['pourer']@body@np.array(jaw['transform'])
def place(shape,T):
 t=gp_Trsf();t.SetValues(*T[:3,:4].ravel());return BRepBuilderAPI_Transform(shape,t,True).Shape()
shape1=place(geom.read_step(S/'parts'/f"{jaw['part']}.step"),jawT);shape2=place(geom.read_step(L.root/next(f for f in sub.instances['developer'].info['files'] if f.endswith('.step'))),dev);d=BRepExtrema_DistShapeShape(shape1,shape2);d.Perform();out=dict(sample_s=5.3,step='s6',exact_step_distance_mm=d.Value(),threshold_mm=3.,developer_release_s=release['t']);print(json.dumps(out,indent=2));assert d.Value()<.5
(Path(__file__).parent/'exact_clearance.json').write_text(json.dumps(out,indent=2))
