"""Targeted STEP Booleans at the two officially blocked insertion poses.

Reads final artifacts only; does not run or modify the grader or submission.
"""
from pathlib import Path
import json,sys
import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
D=Path(__file__).resolve().parent
PIPE=D.parents[1]/'pipeline'
sys.path.insert(0,str(PIPE))
from wetlab_verify import geom
S=D.parent/'run3/workspace/submission'
assembly=json.loads((S/'assembly.json').read_text())
I={i['id']:i for i in assembly['instances']}
def shape(name):
 i=I[name]
 return geom.shape_transformed(geom.read_step(S/'parts'/(i['part']+'.step')),np.asarray(i['transform']))
body=shape('feeder_body')
rows=[]
for name,direction,offsets in [('feed_screw',[-1,0,0],[0,1,2,5,10]),('feed_coupling',[0,0,-1],[0,1,2,5,10,20])]:
 original=shape(name)
 for off in offsets:
  predecessor=geom.shape_transformed(original,geom.translation(-np.array(direction)*off))
  op=BRepAlgoAPI_Common(predecessor,body);op.Build();common=op.Shape()
  volume=geom.shape_volume(common)
  box=Bnd_Box();BRepBndLib.AddOptimal_s(common,box,False,False)
  rows.append(dict(part=name,insertion_direction=direction,backoff_mm=off,exact_common_mm3=volume,
                   common_world_bounds_mm=list(box.Get()) if not box.IsVoid() else None))
out=dict(method=__doc__,pairs=rows)
(D/'assembly_probe.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
