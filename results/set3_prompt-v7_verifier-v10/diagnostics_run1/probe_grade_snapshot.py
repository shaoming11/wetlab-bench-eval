"""Exact STEP intersections for FIRST solver attempt's grading-time snapshot only.
Latest terminal workspace is a distinct ungraded attempt and is intentionally unused.
"""
import json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import geom
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
SUB=ROOT/'final_evaluation_v4/excluded_run/workspace_at_grading/submission';LIB=PIPE/'task/library';D=Path(__file__).parent
asm=json.loads((SUB/'assembly.json').read_text());I={x['id']:x for x in asm['instances']};man=json.loads((LIB/'library_manifest.json').read_text())['parts']
def shape(i,shift):
 x=I[i];part=x['part'];path=LIB/next(y for y in man[part]['files'] if y.endswith('.step')) if part in man else SUB/'parts'/f'{part}.step';s=geom.read_step(path);a=np.array(x['transform'],float);a[:3,3]+=shift;t=gp_Trsf();t.SetValues(*a[:3,:4].ravel());return BRepBuilderAPI_Transform(s,t,True).Shape()
def volume(a,b,shift):
 common=BRepAlgoAPI_Common(shape(a,shift),shape(b,np.zeros(3))).Shape();g=GProp_GProps();BRepGProp.VolumeProperties_s(common,g);return g.Mass()
cases=[('feeder_motor','feeder_cartridge',[-1,0,0],1),('stage_motor','stage_gantry',[0,0,1],1),('feeder_bridge','index_plate',[0,0,-1],40)]
seq=json.loads((SUB/'assembly_sequence.json').read_text())['steps'];out={'scope':'FIRST SOLVER ATTEMPT — grading-time snapshot only','source_submission':str(SUB.relative_to(ROOT)),'cases':[]}
for moving,fixed,d,off in cases:
 baseline=volume(moving,fixed,np.zeros(3));shift=-np.array(d,float)*off;moved=volume(moving,fixed,shift)
 row=dict(moving=moving,blocker=fixed,declared_insert_direction=d,backward_offset_mm=off,baseline_common_mm3=baseline,displaced_common_mm3=moved,new_interference_mm3=moved-baseline,translation_mm=shift.tolist());out['cases'].append(row);print(json.dumps(row),flush=True);assert moved-baseline>2
for n,step in enumerate(seq):
 if any(x in json.dumps(step) for x in ['feeder_motor','stage_motor','feeder_bridge','index_plate']) or step.get('mount')=='feeder':out.setdefault('relevant_sequence_steps',[]).append(dict(step_index=n,**step))
(D/'grade_snapshot_exact_intersections.json').write_text(json.dumps(out,indent=2)+'\n')
