import argparse
import csv
import itertools
import json
import math
from collections import defaultdict

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from geometry import arm_meshes,assembly,entries,mesh,scratch
from layout import OUT
from motion import data,model,site,base


class Collider:
    def __init__(self,name,vertices,faces,matrix):
        self.name=name;self.geometry=fcl.BVHModel();self.geometry.beginModel(len(vertices),len(faces));self.geometry.addSubModel(vertices,faces);self.geometry.endModel();self.obj=fcl.CollisionObject(self.geometry);self.bounds=np.array([vertices.min(0),vertices.max(0)]);self.update(matrix)

    def update(self,matrix):
        self.matrix=matrix;rot=matrix[:3,:3];centre=rot@np.mean(self.bounds,axis=0)+matrix[:3,3];half=abs(rot)@np.ptp(self.bounds,axis=0)/2;self.lo,self.hi=centre-half,centre+half
        self.obj.setTransform(fcl.Transform(rot,matrix[:3,3]))


def gap(first,second):
    return fcl.distance(first.obj,second.obj,fcl.DistanceRequest(),fcl.DistanceResult())


def mechanism(name,degrees):
    spec=assembly['mechanisms'][name];pivot=np.array(spec['axis_point']);rotation=Rotation.from_rotvec(np.array(spec['axis_dir'])*math.radians(degrees)).as_matrix();matrix=np.eye(4);matrix[:3,:3]=rotation;matrix[:3,3]=pivot-rotation@pivot;return matrix


def run(stride,offsets=None,tag='replay'):
    process=json.loads((OUT/'process.json').read_text());seated={row['part']:row['locating_part'] for row in csv.DictReader((OUT/'located.csv').open())};objects=process['objects']
    origin={name:np.array(item['transform']) for name,item in entries.items()};scene={name:Collider(name,mesh(item['part']).vertices,mesh(item['part']).faces,origin[name]) for name,item in entries.items()}
    from trimesh.creation import box
    floor=box(extents=[1829,762,45]);floorpos=np.eye(4);floorpos[2,3]=-22.5;scene['table']=Collider('table',floor.vertices,floor.faces,floorpos)
    frames={};parts={};prescribed={};state={};site_records={};grips={};fkin={};ordered=list(scene)
    for arm in assembly['arms']:
        parts[arm]={};prescribed[arm]=base(arm);fkin[arm]={};site_records[arm]=[]
        if offsets:
            dx,dy,yaw=offsets[arm];prescribed[arm][:2,3]+=[dx,dy];prescribed[arm][:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix()@prescribed[arm][:3,:3]
        for name,body,vertices,faces,matrix in arm_meshes(np.zeros(6)):
            link=data.body(body);pose=np.eye(4);pose[:3,:3]=link.xmat.reshape(3,3);pose[:3,3]=link.xpos*1000;fkin[arm][name]=(link.id,np.linalg.inv(pose)@matrix)
            parts[arm][name]=Collider(arm+':'+name,vertices,faces,matrix)
    held={};world=origin.copy();angles=defaultdict(float);worst={};pour_samples=[];active={};stats=dict(min_sigma=1.,max_speed=0.,max_velocity=0.,max_acceleration=0.,max_jerk=0.,max_torque=0.,min_joint_margin=10.,frames=0)
    jac=np.zeros((3,6));contact_events=defaultdict(list)
    for index in range(1,9):
        step=f's{index}';tracks={arm:np.loadtxt(OUT/'trajectories'/f'{step}_{arm}.csv',skiprows=1,delimiter=',')[:,1:] for arm in parts};count=len(tracks['pourer']);events=defaultdict(list);keyframes={0,count-1}
        for event in process['events']:
            if event['step']==step:
                tick=round(event['t']*50);events[tick].append(event);keyframes.add(tick)
        motions=[move for move in process['mechanisms'] if move['step']==step];velocities={};accels={}
        for arm,track in tracks.items():
            for order,field in [(1,'max_velocity'),(2,'max_acceleration'),(3,'max_jerk')]:stats[field]=max(stats[field],abs(np.diff(track,axis=0,n=order)*50**order).max())
            stats['min_joint_margin']=min(stats['min_joint_margin'],(track-model.jnt_range[:,0]).min(),(model.jnt_range[:,1]-track).min());velocities[arm]=np.gradient(track,.02,axis=0);accels[arm]=np.gradient(velocities[arm],.02,axis=0)
        for tick in range(count):
            check=(tick%stride==0 or tick in keyframes);time=tick/50;stats['frames']+=1
            for arm,track in tracks.items():
                data.qpos[:]=track[tick];data.qvel[:]=velocities[arm][tick];mj.mj_forward(model,data);mj.mj_jacSite(model,data,jac,None,site);stats['min_sigma']=min(stats['min_sigma'],np.linalg.svd(jac[:,:5],compute_uv=False)[-1]);stats['max_speed']=max(stats['max_speed'],np.linalg.norm(jac@data.qvel));data.qacc[:]=accels[arm][tick];mj.mj_inverse(model,data);stats['max_torque']=max(stats['max_torque'],np.max(abs(data.qfrc_inverse+1.1772*jac[2])))
                if not check:continue
                matrices=np.zeros((model.nbody,4,4));matrices[:,3,3]=1;matrices[:,:3,:3]=data.xmat.reshape(-1,3,3);matrices[:,:3,3]=data.xpos*1000;matrices=prescribed[arm]@matrices;grips[arm]=matrices[model.body('gripper').id];
                for name,collider in parts[arm].items():
                    bid,relative=fkin[arm][name];collider.update(matrices[bid]@relative)
            if not check:continue
            amounts=angles.copy()
            for move in motions:amounts[move['name']]+=move['delta']*np.clip((time-move['t0'])/(move['t1']-move['t0']),0,1)
            for mech in assembly['mechanisms']:
                moving=assembly['mechanisms'][mech]['moving'];motion=mechanism(mech,amounts[mech]);
                for name in moving:world[name]=motion@origin[name];scene[name].update(world[name])
                for name,fixture in seated.items():
                    if fixture in moving and name not in held:world[name]=motion@origin[name];scene[name].update(world[name])
            for obj,(arm,relative) in held.items():world[obj]=grips[arm]@relative;scene[obj].update(world[obj])
            for event in events[tick]:
                name=objects[event['object']];arm=event['arm'];kind=event['type']
                if kind=='grasp':held[name]=(arm,np.linalg.inv(grips[arm])@world[name]);seated.pop(name,None)
                if kind=='release':
                    held.pop(name);seated[name]=event['seat']
                    for mech,spec in assembly['mechanisms'].items():
                        if event['seat'] in spec['moving']:origin[name]=np.linalg.inv(mechanism(mech,amounts[mech]))@world[name]
                if kind=='pour_start':active[arm]=(name,objects[event['target']])
                if kind=='pour_end':active.pop(arm,None)
            for arm,(name,target) in active.items():
                centre=world[name][:3,3]+74*world[name][:3,2];normal=world[name][:3,2];horizontal=np.array([0.,0.,-1.]);direction=horizontal-normal*np.dot(horizontal,normal);targetcentre=world[target][:3,3]+(104 if target=='funnel' else 74)*world[target][:3,2]
                if np.linalg.norm(direction)>.02:
                    lip=centre+28*direction/np.linalg.norm(direction);pour_samples.append([step,round(time,3),float(np.linalg.norm((lip-targetcentre)[:2])),float(lip[2]-targetcentre[2]),float(np.degrees(math.acos(np.clip(normal[2],-1,1))))])
            lower=np.array([scene[name].lo for name in ordered]);upper=np.array([scene[name].hi for name in ordered]);
            for arm in parts:
                own=[(name,collider) for name,collider in parts[arm].items()]+[(name,scene[name]) for name,(owner,_) in held.items() if owner==arm];other='transfer' if arm=='pourer' else 'pourer'
                for name,collider in own:
                    mask=np.all(upper>=collider.lo-3,axis=1)&np.all(lower<=collider.hi+3,axis=1);candidates=[(ordered[i],scene[ordered[i]]) for i in np.flatnonzero(mask)]
                    if arm=='pourer':candidates.extend((other+':'+link,part) for link,part in parts[other].items() if np.all(part.lo<=collider.hi+3) and np.all(part.hi>=collider.lo-3))
                    for target,obstacle in candidates:
                        if target==name or (target in held and held[target][0]==arm and name.endswith('cheek')):continue
                        if name in ['0','1','2','3'] and (target.startswith(arm) or target in ['runner0','runner3']):continue
                        distance=gap(collider,obstacle)
                        if distance<2.999:
                            key=(arm,name,target);record=[float(distance),step,time]
                            if key not in worst or record[0]<worst[key][0]:worst[key]=record
                            contact_events[(step,arm,name,target)].append(time)
        for move in motions:angles[move['name']]+=move['delta']
        print(step,'checked',len(worst),'unique close pairs',flush=True)
    output=dict(stats=stats,clearance_stride=stride,worst={'/'.join(key):val for key,val in worst.items()},contacts={'/'.join(key):[min(times),max(times)] for key,times in contact_events.items()},pour_samples=pour_samples)
    (scratch/(tag+'.json')).write_text(json.dumps(output,indent=1));print(stats)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--stride',type=int,default=10);parser.add_argument('--corner',type=int,default=-1);args=parser.parse_args();corners=list(itertools.product([-2,2],[-2,2],[-.5,.5]));offsets=None if args.corner<0 else {'pourer':corners[args.corner%8],'transfer':corners[args.corner//8]};run(args.stride,offsets,'replay' if offsets is None else f'corner_{args.corner}')
