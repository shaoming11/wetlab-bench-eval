import csv
import json
from collections import defaultdict
from pathlib import Path

import FreeCAD as App
import Part
import numpy as np

from layout import LIB,OUT


def check():
    assembly=json.loads((OUT/'assembly.json').read_text());manifest=json.loads((LIB/'library_manifest.json').read_text())['parts'];lookup={item['id']:item for item in assembly['instances']};shapes={};families={};original={};scopes=defaultdict(list);bad={};tests=0
    shapes['table']=Part.makeBox(1829,762,45,App.Vector(-914.5,-381,-45));scopes['bench']=['table'];families['table']='table';schedule={row['id']:row['receiver'] for row in csv.DictReader((OUT/'fasteners.csv').open())}
    for name,item in lookup.items():
        part=item['part'];families[name]=manifest.get(part,{}).get('category','print')
        if part not in original:
            if families[name]=='screw':
                spec=manifest[part];original[part]=Part.makeCylinder(spec['d']/2,spec['length'],App.Vector(0,0,-spec['length'])).fuse(Part.makeCylinder(spec['head_dia']/2,spec['head_h']))
            else:original[part]=Part.read(str(LIB/(part+'.step') if part in manifest else OUT/'parts'/(part+'.step')))
        shape=original[part].copy();matrix=App.Matrix();matrix.A=np.array(item['transform']).ravel().tolist();shape.Placement=App.Placement(matrix).multiply(shape.Placement);shapes[name]=shape
    def insert(group,scope,direction):
        nonlocal tests
        for offset in [2.,7.,18.,40.,85.,150.]:
            shift=App.Vector(*(np.array(direction)*-offset));
            for name in group:
                if name not in shapes:continue
                sample=shapes[name].copy();sample.translate(shift)
                for before in scope:
                    if before not in shapes or (name,before) in bad or schedule.get(name)==before:continue
                    if {families[name],families[before]}=={'tnut','extrusion'}:continue
                    if not sample.BoundBox.intersect(shapes[before].BoundBox):continue
                    result=sample.common(shapes[before]);tests+=1
                    if result.Volume>1 and result.Area and 2*result.Volume/result.Area>.3:bad[name,before]=[offset,result.Volume,2*result.Volume/result.Area];print('blocked',name,before,bad[name,before],flush=True)
        scope.extend(group)
    for step in json.loads((OUT/'assembly_sequence.json').read_text())['steps']:
        scope=scopes[step['scope']];mounted=step.get('mount')
        if mounted:insert(scopes.pop(mounted),scope,step['insert_dir'].get(mounted,[0,0,-1]))
        for name in step['add']:insert([name],scope,step['insert_dir'].get(name,[0,0,-1]))
    result=dict(exact_common_tests=tests,overlaps={'/'.join(key):value for key,value in bad.items()});Path('/tmp/bench/insertion.json').write_text(json.dumps(result,indent=1));print(tests,len(bad))


if __name__=='__main__':check()
