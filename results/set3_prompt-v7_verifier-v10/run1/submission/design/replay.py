import argparse
import csv
import itertools
import json
from collections import Counter
import fcl
from scipy.spatial.transform import Rotation
from geometry import ASSEMBLY, MESHES, arm_geometry, placed, triangles
from layout import BASE, BODY, CENTRE, DATA, MODEL, OUT, SITE, forward, mujoco, np, transform

PROCESS=json.loads((OUT/'process.json').read_text()); PAIRS=list(BASE)

def kinematics():
    velocity=acceleration=jerk=speed=torque=rest=0.;sigma=slack=100.;samples=0;starts={};previous={}
    for step in range(1,9):
        for arm in BASE:
            array=np.loadtxt(OUT/'trajectories'/f's{step}_{arm}.csv',delimiter=',',skiprows=1);q=array[:,1:];samples+=len(q)
            if step==1:starts[arm]=q[0]
            if step!=1:rest=max(rest,np.max(abs(previous[arm]-q[0])))
            previous[arm]=q[-1];dt=np.diff(array[:,0]);assert np.allclose(dt,.02)
            diff=[np.diff(q,n=index,axis=0)/.02**index for index in [1,2,3]]
            velocity=max(velocity,np.abs(diff[0]).max());acceleration=max(acceleration,np.abs(diff[1]).max());jerk=max(jerk,np.abs(diff[2]).max());slack=min(slack,np.min(q-MODEL.jnt_range[:,0]),np.min(MODEL.jnt_range[:,1]-q))
            qvel=np.gradient(q,.02,axis=0);qacc=np.gradient(qvel,.02,axis=0);site_pos=[];jacobians=[];generalized=[]
            for angles,vel,acc in zip(q,qvel,qacc):
                DATA.qpos[:]=angles;DATA.qvel[:]=vel;mujoco.mj_forward(MODEL,DATA);DATA.qacc[:]=acc;mujoco.mj_inverse(MODEL,DATA)
                jac=np.zeros((3,6));mujoco.mj_jacSite(MODEL,DATA,jac,None,SITE)
                sigma=min(sigma,np.linalg.svd(jac[:,:5],compute_uv=False)[-1]);site_pos.append(DATA.site_xpos[SITE].copy());jacobians.append(jac);generalized.append(DATA.qfrc_inverse.copy())
            vsite=np.gradient(site_pos,.02,axis=0);speed=max(speed,np.linalg.norm(vsite,axis=1).max());asite=np.gradient(vsite,.02,axis=0)
            payload=np.einsum('nij,ni->nj',np.array(jacobians),.12*(asite-[0,0,-9.81]))
            torque=max(torque,np.abs(np.array(generalized)+payload).max())
    return dict(samples=samples,velocity_rad_s=velocity,acceleration_rad_s2=acceleration,jerk_rad_s3=jerk,position_sigma_min_m_rad=sigma,site_speed_m_s=speed,model_plus_payload_Nm=torque,joint_limit_slack_rad=slack,step_discontinuity_rad=rest,cycle_error_rad=max(np.max(abs(starts[key]-previous[key])) for key in BASE))

class Collider:
    def __init__(self):self.models={};self.entries={};self.bounds={};self.frames={};self.radii={};self.distance_cache={}
    def place(self,ident,key,pose):
        if key not in self.models:
            mesh=MESHES[key] if key.startswith('robot:') else triangles(key);model=fcl.BVHModel();model.beginModel(len(mesh.vertices),len(mesh.faces));model.addSubModel(mesh.vertices,mesh.faces);model.endModel();self.models[key]=model
            bbox=mesh.bounds;self.bounds[key]=(bbox.mean(0),(bbox[1]-bbox[0])/2)
        xf=fcl.Transform(pose[:3,:3],pose[:3,3]);centre,half=self.bounds[key];centre=pose[:3,:3]@centre+pose[:3,3];radius=abs(pose[:3,:3])@half
        entry=self.entries.get(ident)
        if entry is None:obj=fcl.CollisionObject(self.models[key],xf)
        else:obj=entry[0];obj.setTransform(xf)
        self.entries[ident]=(obj,centre-radius,centre+radius);self.frames[ident]=pose;self.radii[ident]=np.linalg.norm(abs(self.bounds[key][0])+self.bounds[key][1])

    def distance_below_three(self,first,second):
        cachekey=(first,second);one,two=self.frames[first],self.frames[second]
        orient=two[:3,:3].T@one[:3,:3];pos=two[:3,:3].T@(one[:3,3]-two[:3,3]);previous=self.distance_cache.get(cachekey)
        if previous is not None:
            old_rot,old_pos,old_distance=previous
            change=np.linalg.norm(old_pos-pos)+self.radii[first]*np.linalg.norm(old_rot-orient)
            if old_distance-change>=3:return 3.
        dist=fcl.distance(self.entries[first][0],self.entries[second][0]);self.distance_cache[cachekey]=(orient,pos,dist)
        return dist

def clearance(stride):
    coll=Collider(); poses={};parts={}; hits={};last={}; min_y=1000.;min_tilt=180.;max_pour_error=0.;matched=0;stepsizes={};grasps=[]
    for item in ASSEMBLY['instances']:
        key=item['id'];poses[key]=np.array(item['transform']);parts[key]=item['part'];coll.place(key,parts[key],poses[key])
    located={row['part']:row['locating_part'] for row in csv.DictReader((OUT/'located.csv').open())}
    held={};pouring={};mechanisms=ASSEMBLY['mechanisms'];objects=PROCESS['objects'];min_hold_margin=1000.
    for step in range(1,9):
        stepid=f's{step}';arrays={arm:np.loadtxt(OUT/'trajectories'/f'{stepid}_{arm}.csv',delimiter=',',skiprows=1) for arm in BASE}
        events=[ev for ev in PROCESS['events'] if ev['step']==stepid];motions=[mv for mv in PROCESS['mechanisms'] if mv['step']==stepid];start={key:value.copy() for key,value in poses.items()}
        mech_starts={};seen_motions={};ends=sorted(set([round(ev['t']*50) for ev in events]+[round(mv[edge]*50) for mv in motions for edge in ['t0','t1']]))
        count=len(arrays['pourer']); stepsizes[stepid]=0
        for index in sorted(set(range(0,count,stride))|{count-1}|set(ends)):
            t=index*.02;robot={};bodies={};gripperposes={};nearest_event={}
            for arm in BASE:
                q=arrays[arm][index,1:];geoms=arm_geometry(arm,q,BASE[arm]);robot[arm]=[]
                for num,(key,frame,body) in enumerate(geoms):
                    ident=f'{arm}:{num}:{key}';coll.place(ident,key,frame);robot[arm].append(ident);bodies[ident]=body
                gripperposes[arm]=forward(arm,q)
                near=[ev for ev in events if ev.get('arm')==arm and ev['type'] in ('grasp','release') and abs(t-ev['t'])<=2.4]
                nearest_event[arm]=min(near,key=lambda ev:abs(t-ev['t'])) if near else None
            for mi,motion in enumerate(motions):
                if t+1e-8<motion['t0'] or mi in seen_motions:continue
                mech=mechanisms[motion['name']];p=np.array(mech['axis_point']);axes=np.array(mech['axis_dir']);members=set(mech['moving'])
                for _ in range(3):members.update(ident for ident,seat in located.items() if seat in members)
                if mi not in mech_starts:mech_starts[mi]={key:poses[key].copy() for key in members}
                frac=np.clip((t-motion['t0'])/(motion['t1']-motion['t0']),0,1);rot=Rotation.from_rotvec(axes*np.deg2rad(motion['delta'])*frac).as_matrix();motionpose=transform(p-rot@p,rot)
                for key,frame in mech_starts[mi].items():poses[key]=motionpose@frame;coll.place(key,parts[key],poses[key])
                if frac>=1-1e-9:seen_motions[mi]=True
            for arm,(ident,rel,seat) in held.items():poses[ident]=gripperposes[arm]@rel;coll.place(ident,parts[ident],poses[ident])
            for ev in events:
                if round(ev['t']*50)!=index:continue
                arm=ev['arm'];ident=objects[ev['object']]
                if ev['type']=='grasp':
                    held[arm]=(ident,np.linalg.inv(gripperposes[arm])@poses[ident],ev['seat']);located.pop(ident,None)
                    gaps=[fcl.distance(coll.entries[jaw][0],coll.entries[ident][0]) for jaw in robot[arm][-2:]];grasps.append([stepid,t,ident,gaps])
                elif ev['type']=='release': held.pop(arm);located[ident]=ev['seat']
                elif ev['type']=='pour_start':pouring[arm]=(ident,objects[ev['target']]);
                elif ev['type']=='pour_end':pouring.pop(arm)
            for arm,(ident,target) in pouring.items():
                pose=poses[target];radius=48.6 if target=='funnel' else 26.8;top=104 if target=='funnel' else 74
                mouth=pose[:3,3]+pose[:3,2]*top;lip=gripperposes[arm]@np.r_[CENTRE+[-28,-30,0],1.];error=np.linalg.norm((lip[:3]-mouth)[:2]);max_pour_error=max(max_pour_error,error);min_hold_margin=min(min_hold_margin,radius-error)
            worldids=list(parts);allids=worldids+robot['transfer']+robot['pourer'];lows=np.array([coll.entries[key][1] for key in allids]);highs=np.array([coll.entries[key][2] for key in allids]);min_y=min(min_y,lows[len(parts):,1].min());
            for arm,armlist in robot.items():
                obj=held.get(arm);active=armlist+([obj[0]] if obj else [])
                for ident in active:
                    fobj,low,high=coll.entries[ident];mask=((highs>=low-3)&(lows<=high+3)).all(1)
                    for j in np.flatnonzero(mask):
                        other=allids[j]
                        if other==ident:continue
                        if other in armlist and ident in armlist:
                            if other<=ident or abs(bodies[other]-bodies[ident])<=1:continue
                        if bodies.get(ident,-1)==1 and (other.startswith(arm+'_') or other.startswith('shoe_'+arm)):continue
                        if obj and ((ident in armlist[-2:] and other==obj[0]) or (ident==obj[0] and other in armlist[-2:])):continue
                        near=nearest_event[arm]
                        if near and ident in armlist[-2:] and other==objects[near['object']]:continue
                        if obj and ident==obj[0] and (other==obj[2] or (near and other==near['seat'])):continue
                        key=(stepid,arm,ident,other);old=hits.get(key)
                        if old and old[0]<=0:continue
                        distance=coll.distance_below_three(ident,other)
                        if distance<2.999 and (not old or distance<old[0]):hits[key]=(distance,t)
            stepsizes[stepid]+=1
    return dict(stride=stride,samples=stepsizes,near_pairs=[list(key)+[round(value[0],4),round(value[1],2)] for key,value in hits.items()],grasp_gaps_mm=grasps,min_y_box_mm=min_y,max_nominal_lip_offset_mm=max_pour_error,min_nominal_lip_margin_mm=min_hold_margin,final_funnel=poses[objects['funnel']][:3,3].tolist())

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--stride',type=int,default=10);parser.add_argument('--output');parser.add_argument('--mode',choices=['motion','clearance'],default='motion');args=parser.parse_args()
    stats=kinematics() if args.mode=='motion' else clearance(args.stride)
    (OUT/(args.output or args.mode+'_report.json')).write_text(json.dumps(stats,indent=2)+'\n');print('Done',args.mode)
