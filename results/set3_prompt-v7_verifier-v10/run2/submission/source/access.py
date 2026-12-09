import csv
import json
import math
from collections import defaultdict

import fcl
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from geometry import arm_meshes,entries,manifest,mesh,scratch
from layout import LIB,OUT
from motion import Cycle,base
from replay import Collider


def screen(long_end=False):
    steps=json.loads((OUT/'assembly_sequence.json').read_text())['steps'];bolts={row['id']:row for row in csv.DictReader((OUT/'fasteners.csv').open())};scopes=defaultdict(list);items={};keys={};results={}
    slab=trimesh.creation.box(extents=[1829.,762.,45.]);location=np.eye(4);location[2,3]=-22.5;items['table']=Collider('table',slab.vertices,slab.faces,location);scopes['bench'].append('table')
    for size,filename in [(2.5,'2p5'),(3.,'3'),(4.,'4')]:
        asset=trimesh.load_mesh(LIB/'tools'/f'hex_key_{filename}mm.stl');vertices=asset.vertices
        if long_end:
            end=vertices[vertices[:,0]>vertices[:,0].max()-.01];tip=(end.max(0)+end.min(0))/2;vertices=(vertices-tip)@Rotation.from_euler('y',90,degrees=True).as_matrix().T
        keys[size]=Collider(str(size),vertices,asset.faces,np.eye(4))
    for name,item in entries.items():
        shape=mesh(item['part']);items[name]=Collider(name,shape.vertices,shape.faces,np.array(item['transform']))
    for step in steps:
        prior=scopes[step['scope']];mount=step.get('mount')
        if mount:prior.extend(scopes.pop(mount))
        for name in step['add']:
            if name.startswith('arm:'):
                arm=name[4:]
                for tag,body,vertices,faces,matrix in arm_meshes(Cycle().park[arm]):
                    index=name+':'+tag;items[index]=Collider(index,vertices,faces,base(arm)@matrix);prior.append(index)
                continue
            if name in bolts:
                spec=manifest[entries[name]['part']];tool=keys[spec['hex_key']];origin=np.array(entries[name]['transform']);obstacles=[items[other] for other in prior];mask=[]
                angles=np.arange(0,360,5.);prelo=[obstacle.lo for obstacle in obstacles];prehi=[obstacle.hi for obstacle in obstacles];why=defaultdict(int)
                for angle in angles:
                    orientation=origin[:3,:3]@Rotation.from_euler('z',angle,degrees=True).as_matrix();clear=True
                    for offset in [0,spec['length']/2,spec['length'],spec['length']+12]:
                        matrix=origin.copy();matrix[:3,:3]=orientation;matrix[:3,3]+=origin[:3,2]*(spec['head_h']-spec['socket_depth']+offset);tool.update(matrix)
                        if not obstacles:continue
                        broad=np.all(prehi>=tool.lo,axis=1)&np.all(prelo<=tool.hi,axis=1)
                        for index in np.flatnonzero(broad):
                            other=obstacles[index];hits=fcl.collide(tool.obj,other.obj,fcl.CollisionRequest(),fcl.CollisionResult())
                            if hits:clear=False;why[other.name]+=1;break
                        if not clear:break
                    mask.append(clear)
                safe=max((len(list(group)) for value,group in __import__('itertools').groupby(mask+mask) if value),default=0);arc=max(0,min(360,5*(safe-1)));results[name]=dict(sampled_arc_deg=arc,obstacles=dict(why))
            prior.append(name)
    (scratch/('access_long.json' if long_end else 'access.json')).write_text(json.dumps(results,indent=1));print('sample failures:',[(name,result['sampled_arc_deg'],result['obstacles']) for name,result in results.items() if result['sampled_arc_deg']<60]);print('sampled',len(results),'screws')


if __name__=='__main__':screen('--long' in __import__('sys').argv)
