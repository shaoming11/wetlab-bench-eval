"""Read-only investigation of clean v10 final2's named-locator tilt proxy."""
import sys,json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import geom
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
D=Path(__file__).parent;S=ROOT/'final_evaluation_v4/run2/workspace_at_grading/submission';L=PIPE/'task/library';a=json.loads((S/'assembly.json').read_text());I={x['id']:x for x in a['instances']};M=json.loads((L/'library_manifest.json').read_text())['parts'];shapes={};meshes={}
for n in ['live_shoe','scale_bar','pan']:
 p=I[n]['part'];path=L/next(f for f in M[p]['files'] if f.endswith('.step')) if p in M else S/'parts'/f'{p}.step';raw=geom.read_step(path);T=np.array(I[n]['transform']);t=gp_Trsf();t.SetValues(*T[:3,:4].ravel());shapes[n]=BRepBuilderAPI_Transform(raw,t,True).Shape();meshes[n]=geom.transformed(geom.load_mesh_cached(path,D/'cache'),T)
bar=geom.fcl_obj(geom.fcl_bvh(meshes['scale_bar']));shoe=geom.fcl_obj(geom.fcl_bvh(meshes['live_shoe']));d=np.array([0.,0.,1.]);settle=0
while settle<12:
 geom.fcl_set(shoe,geom.translation(-d*(settle+.25)))
 if geom.fcl_collide(shoe,bar):break
 settle+=.25
plays={}
for direction in [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0)]:
 v=np.array(direction);hit=None
 for step in np.arange(.25,4.001,.25):
  geom.fcl_set(shoe,geom.translation(v*step-d*settle))
  if geom.fcl_collide(shoe,bar):hit=float(step);break
 plays[str(direction)]=hit
out=dict(declared_locator='live_shoe -> scale_bar',lift_out=[0,0,1],frozen_settle_mm=settle,frozen_lateral_first_hits_mm=plays,exact_common_volume_samples_mm3={})
def move(shape,v):
 t=gp_Trsf();t.SetTranslation(__import__('OCP.gp',fromlist=['gp_Vec']).gp_Vec(*map(float,v)));return BRepBuilderAPI_Transform(shape,t,True).Shape()
def commonvol(first,second):
 c=BRepAlgoAPI_Common(first,second).Shape();g=GProp_GProps();BRepGProp.VolumeProperties_s(c,g);return g.Mass()
for nominalsettle in [0,12]:
 rows={}
 for direc in [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0)]:
  vals={}
  for step in [0,.25,.5,1,2,3,4]:
   vals[str(step)]=commonvol(move(shapes['live_shoe'],np.array(direc)*step-[0,0,nominalsettle]),shapes['scale_bar'])
  rows[str(direc)]=vals
 out['exact_common_volume_samples_mm3'][str(nominalsettle)]=rows
# Relative vertical motion: shoe is below bar; downward settling moves it away from the mating underside.
out['exact_vertical_common_mm3']={str(z):commonvol(move(shapes['live_shoe'],[0,0,z]),shapes['scale_bar']) for z in [-12,-1,-.25,0,.25,1]}
print(json.dumps(out,indent=2));(D/'live_shoe_probe.json').write_text(json.dumps(out,indent=2)+'\n');assert settle==12 and all(x is None for x in plays.values())
assembly_vertical={str(z):sum(commonvol(move(shapes[n],[0,0,z]),shapes['scale_bar']) for n in ['pan','live_shoe']) for z in [-.25,-1,-12]}
print('RIGID_PAN_SHOE_VERTICAL_COMMON_MM3',json.dumps(assembly_vertical));out['rigid_pan_shoe_vertical_common_mm3']=assembly_vertical
(D/'live_shoe_probe.json').write_text(json.dumps(out,indent=2)+'\n')
