import itertools
import json
from collections import namedtuple
import numpy as np
import fcl
from geometry import ASSEMBLY, MESHES, arm_geometry, points_of_arm, placed, triangles, OUT, transform

BAG=np.array([560.,360.,230.])
GAP=2.
DIRECTIONS=[]
for order in itertools.permutations(range(3)):
    basis=np.eye(3)[list(order)]
    if np.linalg.det(basis)<0:basis[1]*=-1
    DIRECTIONS.append(basis)

def fold():
    rng=np.random.default_rng(91); models={}
    for index in range(650):
        pose=[0,rng.uniform(-1.74,-.9),rng.uniform(1.28,1.68),rng.uniform(.8,1.65),rng.uniform(-1.6,1.6),0]
        geoms=arm_geometry('pourer',pose,np.eye(4));objs=[]
        for key,frame,body in geoms:
            if key not in models:
                mesh=MESHES[key]; model=fcl.BVHModel();model.beginModel(len(mesh.vertices),len(mesh.faces));model.addSubModel(mesh.vertices,mesh.faces);model.endModel();models[key]=model
            objs.append((body,fcl.CollisionObject(models[key],fcl.Transform(frame[:3,:3],frame[:3,3]))))
        if any(abs(b1-b2)>1 and fcl.collide(first,second) for (b1,first),(b2,second) in itertools.combinations(objs,2)):continue
        if sorted(np.ptp(points_of_arm('pourer',pose),axis=0))[2]<230:return pose
    raise RuntimeError('No folded configuration')

def subtract(spaces,lower,upper):
    pieces=[]
    for lo,hi in spaces:
        if (lo>=upper-1e-7).any() or (hi<=lower+1e-7).any():pieces.append((lo,hi));continue
        for axis in range(3):
            if lower[axis]>lo[axis]+3:
                end=hi.copy();end[axis]=lower[axis];pieces.append((lo,end))
            if upper[axis]<hi[axis]-3:
                start=lo.copy();start[axis]=upper[axis];pieces.append((start,hi))
    if not pieces:return []
    lows=np.array([item[0] for item in pieces]);highs=np.array([item[1] for item in pieces]);kept=[]
    for index,(lo,hi) in enumerate(pieces):
        inside=((lows<=lo).all(1)&(highs>=hi).all(1));inside[index]=False
        if not inside.any():kept.append((lo,hi))
    return kept

def pack():
    q=fold(); geometry={}; original={}
    for item in ASSEMBLY['instances']:
        original[item['id']]=np.array(item['transform']); mesh=triangles(item['part']);geometry[item['id']]=mesh.bounds
    for arm in ASSEMBLY['arms']:
        vertices=points_of_arm(arm,q);geometry['arm:'+arm]=np.array([vertices.min(0),vertices.max(0)])
    dims={key:val[1]-val[0]+GAP for key,val in geometry.items()}
    rank=sorted(dims,key=lambda key:(2.e7 if max(dims[key])>399 else 0)+np.prod(dims[key]),reverse=True)
    spaces=[(np.zeros(3),BAG.copy())];modules=[];armdata={};boxes=[]
    for key in rank:
        candidates=[]
        for rect in spaces:
            lower,upper=rect
            for rot in DIRECTIONS:
                extent=abs(rot)@dims[key];end=lower+extent
                if (end>upper+1e-8).any():continue
                cost=(np.dot(end,[1,1.8,5]),np.prod(upper-lower)-np.prod(extent))
                candidates.append((cost,lower,end,rot))
        if not candidates:raise RuntimeError(('No space',key,dims[key]))
        _,lower,end,rot=min(candidates,key=lambda c:c[0]);spaces=subtract(spaces,lower,end)
        boxes.append((key,lower+GAP/2,end-GAP/2))
        centre=geometry[key].mean(0);pose=transform((lower+end)/2-rot@centre,rot)
        if key.startswith('arm:'):armdata[key[4:]]=dict(q=q,packed_base_transform=pose.tolist())
        else:modules.append(dict(name='packed_'+key,instances=[key],packed_transform=(pose@np.linalg.inv(original[key])).tolist()))
    (OUT/'modules.json').write_text(json.dumps(dict(modules=modules,arms=armdata),indent=2)+'\n')
    separations=[]
    for (_,low1,high1),(_,low2,high2) in itertools.combinations(boxes,2):
        separations.append(np.linalg.norm(np.maximum(0,np.maximum(low1-high2,low2-high1))))
    print('Boxes',len(boxes),'gap',min(separations),'bounds',np.min([box[1] for box in boxes],axis=0),np.max([box[2] for box in boxes],axis=0),'fold',q)

if __name__=='__main__':pack()
