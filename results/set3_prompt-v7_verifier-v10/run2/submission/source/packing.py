import itertools
import json
import math
from collections import defaultdict

import mujoco as mj
import numpy as np
from scipy.optimize import differential_evolution
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from geometry import arm_meshes,entries,hull,mesh,scratch,transformed
from layout import OUT
from motion import data,model

BAG=np.array([560.,360.,230.]);GAP=1.5


def fold():
    links=[]
    for name,body,verts,_,matrix in arm_meshes(np.zeros(6)):
        vertices=verts[ConvexHull(verts).vertices];vertices=transformed(vertices,matrix)
        local=(vertices-data.body(body).xpos*1000)@data.body(body).xmat.reshape(3,3);links.append((data.body(body).id,local))
    def vertices(q):
        data.qpos[:]=q;mj.mj_kinematics(model,data)
        return np.concatenate([points@data.xmat[bid].reshape(3,3).T+data.xpos[bid]*1000 for bid,points in links])
    def loss(values):
        xyz=vertices(np.r_[values[:5],0.]);mj.mj_forward(model,data);penalty=100+4000*max(-contact.dist for contact in data.contact) if data.ncon else 0.;turn=Rotation.from_euler('y',values[5]).as_matrix();span=np.ptp(xyz@turn.T,axis=0);return np.prod(span)/1e6+0.04*max(span.max()-260.,0)+penalty
    bounds=[(-.18,.18),(-1.73,1.7),(-1.66,1.66),(-1.62,1.62),(-2.6,2.8),(-1.6,1.6)];result=differential_evolution(loss,bounds,seed=8,popsize=9,maxiter=43,tol=.002,polish=False)
    q=np.r_[result.x[:5],0.];transform=np.eye(4);transform[:3,:3]=Rotation.from_euler('y',result.x[5]).as_matrix();return q,transform,transformed(vertices(q),transform)


def groups():
    result=defaultdict(list)
    for name,item in entries.items():
        if name.startswith(('carousel','stage')):
            prefix=name.split('_')[0] if '_' in name else ''
            if name.startswith(('carouselear','stageear')):prefix=name.split('ear')[0]
            if name.endswith(('_cassette','_motor','_bearing','_horn')) or name.startswith(('carouselear','stageear')):group=prefix+'_cassette_unit'
            else:group=name
        elif name.startswith(('meter','auger_','feed_bin','dogpin','tubetab')) and not name.startswith('metertab'):group='doser'
        elif name in ['pan','live_shoe','scale_bar','scale_tower','scale_cap'] or name.startswith(('liveshoe','scalecap')):group='weighing_unit'
        elif name in ['electronics_tray','controller']:group='control_unit'
        else:group=name
        if item['part'].startswith('fasteners/') and group==name and name.endswith(('_T','_N')):group=name[:-2]
        result[group].append(name)
    return result


def rotations():
    options=[]
    for perm in itertools.permutations(range(3)):
        rotation=np.eye(3)[list(perm)]
        if np.linalg.det(rotation)<0:rotation[0]*=-1
        options.append(rotation)
    return options


def run():
    q,tip,folded=fold();grouped=groups();clouds={}
    for name,ids in grouped.items():clouds[name]=np.concatenate([transformed(hull(entries[item]['part']),np.array(entries[item]['transform'])) for item in ids])
    for arm in ['pourer','transfer']:clouds['arm:'+arm]=folded
    bounds={key:np.array([points.min(0),points.max(0)]) for key,points in clouds.items()};options=rotations()
    for attempt in range(120):
        rng=np.random.default_rng(80+attempt);factor=rng.uniform(.85,1.15,len(bounds));order=sorted(bounds,key=lambda key:-(np.prod(np.ptp(bounds[key],axis=0)+GAP)**.65*np.max(np.ptp(bounds[key],axis=0))**.6*factor[list(bounds).index(key)]))
        spaces=[(np.zeros(3),BAG.copy())];placed={}
        for name in order:
            span=bounds[name][1]-bounds[name][0];choices=[]
            for index,(lower,upper) in enumerate(spaces):
                available=upper-lower
                for orientation,rotation in enumerate(options):
                    size=abs(rotation)@span+GAP*2
                    if np.all(size<=available+1e-9):
                        waste=available-size
                        score=sorted(waste)[0]+.03*sorted(waste)[1]+.11*lower[2]+.008*lower[1]
                        choices.append((score,index,orientation,size))
            if not choices:break
            _,index,orientation,size=min(choices,key=lambda val:val[0]);lo=spaces[index][0].copy();hi=lo+size;rotation=options[orientation]
            matrix=np.eye(4);matrix[:3,:3]=rotation;matrix[:3,3]=lo+GAP-(clouds[name]@rotation.T).min(0);placed[name]=matrix
            next_spaces=[]
            for lower,upper in spaces:
                if np.any(lower>=hi-.001) or np.any(upper<=lo+.001):next_spaces.append((lower,upper));continue
                for axis in range(3):
                    if lo[axis]>lower[axis]+.1:
                        end=upper.copy();end[axis]=lo[axis];next_spaces.append((lower,end))
                    if hi[axis]<upper[axis]-.1:
                        start=lower.copy();start[axis]=hi[axis];next_spaces.append((start,upper))
            if next_spaces:
                lowers=np.array([item[0] for item in next_spaces]);uppers=np.array([item[1] for item in next_spaces]);spaces=[]
                for idx,(lower,upper) in enumerate(next_spaces):
                    enclosing=np.all(lowers<=lower,axis=1)&np.all(uppers>=upper,axis=1);enclosing[idx]=False
                    if not np.any(enclosing):spaces.append((lower,upper))
        if len(placed)==len(clouds):break
    else:raise ValueError(('Could not pack',len(placed),len(clouds)))
    mods=[dict(name=name,instances=ids,packed_transform=placed[name].round(10).tolist()) for name,ids in grouped.items()];arms={arm:dict(q=q.tolist(),packed_base_transform=(placed['arm:'+arm]@tip).round(10).tolist()) for arm in ['transfer','pourer']}
    (OUT/'modules.json').write_text(json.dumps(dict(modules=mods,arms=arms),indent=1));print('Packed',len(clouds),'items; arm spans',np.ptp(folded,axis=0),'margin',GAP)


if __name__=='__main__':run()
