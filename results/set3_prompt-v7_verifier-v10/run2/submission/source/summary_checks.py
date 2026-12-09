import csv
import hashlib
import itertools
import json
from collections import Counter

import numpy as np

from geometry import arm_meshes,assembly,entries,hull,manifest,scratch,transformed
from layout import OUT


def check():
    sequence=json.loads((OUT/'assembly_sequence.json').read_text())['steps'];packing=json.loads((OUT/'modules.json').read_text());schedule=list(csv.DictReader((OUT/'fasteners.csv').open()));expected=set(entries);counts=Counter(item['part'] for item in entries.values());assert all(count<=manifest[key]['qty_available'] for key,count in counts.items() if key in manifest)
    assert Counter(name for step in sequence for name in step['add'])==Counter(expected|{'arm:pourer','arm:transfer'});assert Counter(name for mod in packing['modules'] for name in mod['instances'])==Counter(expected)
    screwset={name for name,item in entries.items() if manifest.get(item['part'],{}).get('category')=='screw'};assert Counter(row['id'] for row in schedule)==Counter(screwset)
    bounds=[]
    for module in packing['modules']:
        matrix=np.array(module['packed_transform']);points=np.concatenate([transformed(hull(entries[name]['part']),matrix@np.array(entries[name]['transform'])) for name in module['instances']]);bounds.append([points.min(0),points.max(0)])
    for arm,record in packing['arms'].items():
        matrix=np.array(record['packed_base_transform']);points=np.concatenate([transformed(vertices,matrix@placement) for _,_,vertices,_,placement in arm_meshes(record['q'])]);bounds.append([points.min(0),points.max(0)])
    packed=np.array(bounds);wall=min(packed[:,0,:].min(),(np.array([560,360,230])-packed[:,1,:]).min());clearance=min(np.linalg.norm(np.maximum(0,np.maximum(first[0]-second[1],second[0]-first[1]))) for first,second in itertools.combinations(bounds,2));assert wall>0 and clearance>0
    continuity=0.;dt_error=0.;home={};last={}
    for index in range(1,9):
        for arm in packing['arms']:
            track=np.loadtxt(OUT/'trajectories'/f's{index}_{arm}.csv',skiprows=1,delimiter=',');dt_error=max(dt_error,abs(np.diff(track[:,0])-.02).max());home.setdefault(arm,track[0,1:]);continuity=max(continuity,abs(track[0,1:]-last.get(arm,home[arm])).max());last[arm]=track[-1,1:]
    park_error=max(abs(home[arm]-last[arm]).max() for arm in home);assert max(continuity,dt_error,park_error)<1e-9
    result=dict(instances=len(expected),printed_designs=len(assembly['printed_parts']),screw_rows=len(schedule),packed_bounding_boxes=len(bounds),bag_wall_min_mm=wall,packed_AABB_separation_min_mm=clearance,max_step_boundary_rad=continuity,max_time_interval_error_s=dt_error,max_home_error_rad=park_error)
    (scratch/'summary.json').write_text(json.dumps(result,indent=2));print(result)


if __name__=='__main__':check()
