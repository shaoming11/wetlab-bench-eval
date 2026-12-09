import itertools
from scene import *


def main():
    changes={'rear_pedestal_beam':[[-391,130,0],[-152,194,39.5]],'pedestal_return':[[-391,15,0],[-352,151,47]],'pedestal_upright':[[-391,37,40],[-355,68,153]],'cradle_screw_A':[[-5.4,217.6,22.3],[5.4,228.4,31.5]],'cradle_screw_B':[[-5.4,272.6,22.3],[5.4,283.4,31.5]]};names=list(changes);regions=np.array(list(changes.values()));minimum=np.full(len(names),1e6);worst={};maximum_radius=0;held_minimum=np.full(len(names),1e6);process=json.loads((out/'process.json').read_text())
    for arm,base in bases.items():
        for step_index in range(1,9):
            step='s'+str(step_index);samples=np.loadtxt(out/'trajectories'/f'{step}_{arm}.csv',delimiter=',',skiprows=1);mask=np.zeros(len(samples),dtype=bool);start=None
            for event in process['events']:
                if event['arm']!=arm or event['step']!=step:continue
                if event['type']=='grasp':start=round(50*event['t'])
                elif event['type']=='release':mask[start:round(50*event['t'])+1]=True
            configurations=np.unique(samples[:,1:],axis=0)
            for configuration in configurations:
                transforms=fk(configuration,base)
                for body,matrix in transforms.items():
                    vertices=apply(matrix,skeleton()[body]);low=vertices.min(0);high=vertices.max(0);radial=np.linalg.norm(np.maximum(abs(low[:2]-base[:2,3]),abs(high[:2]-base[:2,3])));maximum_radius=max(maximum_radius,radial);separations=np.linalg.norm(np.maximum(0.,np.maximum(low-regions[:,1],regions[:,0]-high)),axis=1)
                    for index in np.flatnonzero(separations<minimum):worst[names[index]]=[arm,step,body];minimum[index]=separations[index]
            for configuration in np.unique(samples[mask,1:],axis=0):
                mat=forward(arm,configuration);centre=(mat@np.r_[grip_offset,1])[:3];distances=np.linalg.norm(np.maximum(0.,np.maximum(centre-regions[:,1],regions[:,0]-centre)),axis=1)-np.hypot(48,28);held_minimum=np.minimum(held_minimum,distances)
    offset_bound=np.hypot(2,2)+2*maximum_radius*np.sin(np.radians(.5)/2);results={name:dict(arm_aabb_distance_mm=minimum[index],held_sphere_distance_mm=held_minimum[index],arm_witness=worst[name]) for index,name in enumerate(names)};results['base_displacement_bound_mm']=offset_bound;(out/'evidence/revision_clearance.json').write_text(json.dumps(results,indent=2));print(results,flush=True)


if __name__=='__main__':main()
