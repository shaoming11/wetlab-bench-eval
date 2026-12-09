import csv
import itertools
import json
from pathlib import Path

import FreeCAD as App
import Part
import numpy as np
import trimesh

from layout import LIB,OUT

scratch=Path('/tmp/bench');scratch.mkdir(exist_ok=True)
assembly=json.loads((OUT/'assembly.json').read_text());manifest=json.loads((LIB/'library_manifest.json').read_text())['parts']
library={};shapes={};records={};print_metrics={};bad=[];materials=assembly['printed_parts']
for item in assembly['instances']+[{"id":'jaw:'+key,"part":key,"transform":np.eye(4).tolist()} for key in materials if key.endswith('cheek')]:
    name,part=item['id'],item['part'];filename=part.split('/')[-1]
    if part not in library:
        path=LIB/next(file for file in manifest[part]['files'] if file.endswith('.step')) if part in manifest else OUT/'parts'/f'{part}.step'
        raw=Part.read(str(path));library[part]=raw
        if part in materials:
            vertices,faces=raw.tessellate(.045);mesh=trimesh.Trimesh([tuple(vertex) for vertex in vertices],faces);mesh.export(scratch/(filename+'.stl'))
            stl=trimesh.load_mesh(OUT/'parts'/f'{part}_print.stl');height=np.ptp(mesh.vertices@np.array(materials[part]['print_up']));print_metrics[part]=dict(watertight=stl.is_watertight,components=len(stl.split(only_watertight=False)),volume_fraction_error=abs(stl.volume/raw.Volume-1),build_height_error=abs(stl.extents[2]-height),span=stl.extents.tolist())
    matrix=App.Matrix();matrix.A=np.array(item['transform']).ravel().tolist();placed=library[part].copy();placed.Placement=App.Placement(matrix).multiply(placed.Placement);shapes[name]=placed;records[name]=part
with (OUT/'fasteners.csv').open() as handle:fast={line['id']:line['receiver'] for line in csv.DictReader(handle)}
span=[np.inf,np.inf,np.inf,-np.inf,-np.inf,-np.inf];count=0
for first,second in itertools.combinations([name for name in shapes if not name.startswith('jaw:')],2):
    part_a,part_b=records[first],records[second];specs=[manifest.get(part,{}) for part in [part_a,part_b]];cats={spec.get('category') for spec in specs}
    if 'labware' in cats or cats=={'servo','horn'} or ('T-nut' in (part_a+part_b) and '2020_extrusion' in (part_a+part_b)) or fast.get(first)==second or fast.get(second)==first:continue
    if not shapes[first].BoundBox.intersect(shapes[second].BoundBox):continue
    common=shapes[first].common(shapes[second]);vol=common.Volume
    if vol>1 and common.Area and 2*vol/common.Area>.3:bad.append([first,second,vol,2*vol/common.Area]);print('interference',bad[-1],flush=True)
    count+=1
for name,shape in shapes.items():
    if name.startswith(('clamp','jaw:')):continue
    bounds=shape.BoundBox;span[:3]=np.minimum(span[:3],[bounds.XMin,bounds.YMin,bounds.ZMin]);span[3:]=np.maximum(span[3:],[bounds.XMax,bounds.YMax,bounds.ZMax])
report=dict(pair_narrowphase=count,conflicts=bad,prints=print_metrics,site_bounds=list(span));(scratch/'static.json').write_text(json.dumps(report,indent=2));print('completed',count,len(bad),span,flush=True)
