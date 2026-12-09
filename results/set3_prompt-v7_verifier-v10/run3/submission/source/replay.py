import csv
import sys
import fcl
from collections import defaultdict
from scene import *


def geometry(solid):
    shape=fcl.BVHModel();shape.beginModel(len(solid.vertices),len(solid.faces));shape.addSubModel(np.asarray(solid.vertices),np.asarray(solid.faces,dtype=np.int32));shape.endModel();return shape


class Piece:
    def __init__(self,solid):
        self.shape=geometry(solid);self.obj=fcl.CollisionObject(self.shape);self.corners=np.asarray(trimesh.bounds.corners(solid.bounds));self.version=0;self.distances={};self.place(np.eye(4))

    def place(self,matrix):
        if self.version and np.array_equal(matrix,self.mat):return
        self.version+=1;self.mat=matrix;self.obj.setTransform(fcl.Transform(matrix[:3,:3],matrix[:3,3]));verts=apply(matrix,self.corners);self.box=np.array([verts.min(0),verts.max(0)])

    def distance(self,other):
        key=(self.version,other.version);previous=self.distances.get(other)
        if previous and previous[0]==key:return previous[1]
        if np.max(np.maximum(self.box[0]-other.box[1],other.box[0]-self.box[1]))>8:value=1e4
        else:value=fcl.distance(self.obj,other.obj,fcl.DistanceRequest(),fcl.DistanceResult())
        self.distances[other]=(key,value);return value


def evaluate(stride=10,mode='nominal'):
    process=json.loads((out/'process.json').read_text()); locations={row['part']:row['locating_part'] for row in csv.DictReader((out/'located.csv').open())};world={ident:np.array(item['transform']) for ident,item in entries.items()};active={};reports={};violations={};pours=[];grip_errors=[];held_seats={};mins={};previous={};stats=dict(max_vel=0.,max_accel=0.,max_jerk=0.,min_sigma=1.,max_speed=0.,max_loaded_torque=0.,min_limit_margin=10.,min_world_y=1000.);worldparts={ident:Piece(mesh(item['part'])) for ident,item in entries.items() if not item['part'].startswith('fasteners/')}; actors={arm:{name:Piece(solid) for name,solid in links().items()} for arm in bases};
    for ident,item in entries.items():
        if ident not in worldparts:worldparts[ident]=Piece(trimesh.load(root/'library'/(item['part']+'.stl')))
    for ident,body in worldparts.items():body.place(world[ident]);
    stations=list(worldparts);placement={name:matrix.copy() for name,matrix in bases.items()}
    if mode!='nominal':
        sign=1 if mode=='corner_A' else -1
        for name in bases:
            direction=sign if name=='pourer' else -sign;placement[name]=pose(2*direction,-2*direction)@bases[name]@pose(yaw=.5*direction)
    place_before={};moves={};frames=0;check_count=0;bad_jaw={};
    for step_index in range(1,9):
        stepname='s'+str(step_index);samples={arm:np.loadtxt(out/'trajectories'/f'{stepname}_{arm}.csv',delimiter=',',skiprows=1) for arm in bases};times=samples['pourer'][:,0];assert np.allclose(times,samples['transfer'][:,0]) and np.allclose(np.diff(times),.02);event_map=defaultdict(list);mechanism_motion=[move for move in process['mechanisms'] if move['step']==stepname]; open_pour={};lastposes={};
        for event in process['events']:
            if event['step']==stepname:event_map[round(event['t']*50)].append(event)
        for arm,rows in samples.items():
            joints=rows[:,1:];assert arm not in previous or np.max(abs(previous[arm]-joints[0]))<1e-8;previous[arm]=joints[-1];stats['min_limit_margin']=min(stats['min_limit_margin'],np.min(joints-limits[:,0]),np.min(limits[:,1]-joints))
            for order,field in [(1,'max_vel'),(2,'max_accel'),(3,'max_jerk')]:stats[field]=max(stats[field],np.abs(np.diff(joints,n=order,axis=0)).max()*50**order)
            positions=[];gravity=[];jacobs=[];inertias=[];velocities=np.gradient(joints,.02,axis=0);accelerations=np.gradient(velocities,.02,axis=0)
            for index,configuration in enumerate(joints):
                data.qpos[:]=configuration;data.qvel[:]=velocities[index];mj.mj_forward(model,data);data.qacc[:]=accelerations[index];mj.mj_inverse(model,data);jac=np.zeros((3,model.nv));mj.mj_jacSite(model,data,jac,None,model.site('gripperframe').id);stats['min_sigma']=min(stats['min_sigma'],np.linalg.svd(jac[:,:5],compute_uv=False)[-1]);positions.append(data.site('gripperframe').xpos.copy());inertias.append(data.qfrc_inverse.copy());jacobs.append(jac)
            positions=np.array(positions);velocity=np.gradient(positions,.02,axis=0);acceleration=np.gradient(velocity,.02,axis=0);stats['max_speed']=max(stats['max_speed'],np.linalg.norm(np.diff(positions,axis=0),axis=1).max()*50);torque=np.array(inertias)+np.einsum('njk,nj->nk',jacobs,.12*(acceleration+[0,0,9.81]));stats['max_loaded_torque']=max(stats['max_loaded_torque'],abs(torque).max())
        for index,seconds in enumerate(times):
            periodic=index%stride==0 or index==len(times)-1;proceed=periodic or index in event_map or any(abs(seconds-move[edge])<1e-6 for move in mechanism_motion for edge in ['t0','t1']);
            if not proceed:continue
            frames+=1;poses={arm:fk(samples[arm][index,1:],base) for arm,base in placement.items()}
            for move in mechanism_motion:
                if not move['t0']-1e-7<=seconds<=move['t1']+1e-7:continue
                ident=(stepname,move['name'],move['t0']);mechanism=design['mechanisms'][move['name']];members=set(mechanism['moving']);
                while True:
                    extended=members|{obj for obj,seat in locations.items() if seat in members}
                    if extended==members:break
                    members=extended
                if ident not in place_before:place_before[ident]={obj:world[obj].copy() for obj in members}
                phase=np.clip((seconds-move['t0'])/(move['t1']-move['t0']),0,1);angle=move['delta']*phase;matrix=np.eye(4);matrix[:3,:3]=Rotation.from_rotvec(np.radians(angle)*np.array(mechanism['axis_dir'])).as_matrix();pivot=np.array(mechanism['axis_point']);matrix[:3,3]=pivot-matrix[:3,:3]@pivot
                for obj,was in place_before[ident].items():world[obj]=matrix@was
            for arm,(obj,attachment) in active.items():world[obj]=poses[arm]['gripper']@attachment
            for event in event_map[index]:
                arm=event['arm'];obj=event['object'];kind=event['type']
                if kind=='grasp':
                    attachment=np.linalg.inv(poses[arm]['gripper'])@world[obj];active[arm]=(obj,attachment);locations.pop(obj,None);grip_errors.append([stepname,arm,obj,np.linalg.norm((attachment@np.array([0,0,48,1]))[:3]-[0,0,-107])]);held_seats[arm]=event['seat']
                if kind=='release':active.pop(arm);locations[obj]=event['seat'];held_seats.pop(arm,None)
                if kind=='pour_start':open_pour[arm]=dict(object=obj,target=event['target'],max_radius=0.,min_rim_gap=1e6,max_tilt=0.,step=stepname)
            for arm,report in open_pour.items():
                matrix=world[report['object']];axis=matrix[:3,2];vertical=np.array([0,0,1]);down=axis*axis[2]-vertical;lip=matrix[:3,3]+74*axis+28*down/max(1e-8,np.linalg.norm(down));target=world[report['target']];targetheight=104 if report['target']=='funnel' else 74;centre=target[:3,3]+target[:3,2]*targetheight;report['max_radius']=max(report['max_radius'],np.linalg.norm(lip[:2]-centre[:2]));report['min_rim_gap']=min(report['min_rim_gap'],lip[2]-centre[2]);report['max_tilt']=max(report['max_tilt'],np.degrees(np.arccos(np.clip(axis[2],-1,1))))
            for event in event_map[index]:
                if event['type']=='pour_end':pours.append(open_pour.pop(event['arm']))
            for ident,body in worldparts.items():
                if not np.array_equal(world[ident],body.mat):body.place(world[ident])
            boxes=np.array([worldparts[ident].box for ident in stations]);
            for arm,links_group in actors.items():
                for name,body in links_group.items():
                    body.place(poses[arm][name]);stats['min_world_y']=min(stats['min_world_y'],apply(poses[arm][name],skeleton()[name])[:,1].min());
                    for candidate in np.flatnonzero(np.all((boxes[:,0]<=body.box[1]+3)&(boxes[:,1]>=body.box[0]-3),axis=1)):
                        obstacle=stations[candidate];other=worldparts[obstacle]
                        if (name=='base' and (obstacle.startswith(arm+'_shoe') or obstacle.startswith(arm+'_foot_'))) or (arm in active and obstacle==active[arm][0] and name in ['gripper','moving_jaw_so101_v1']):continue
                        distance=body.distance(other)
                        if distance<3-1e-5:
                            key=' / '.join((stepname,arm,name,obstacle));entry=violations.setdefault(key,dict(first=seconds,last=seconds,minimum=distance));entry['last']=seconds;entry['minimum']=min(entry['minimum'],distance)
                if arm in active:
                    held=active[arm][0];body=worldparts[held]
                    for candidate in np.flatnonzero(np.all((boxes[:,0]<=body.box[1]+3)&(boxes[:,1]>=body.box[0]-3),axis=1)):
                        obstacle=stations[candidate];other=worldparts[obstacle]
                        if obstacle in (held,'pan','rack','turntable'):continue
                        distance=body.distance(other)
                        if distance<3-1e-5:
                            key=' / '.join((stepname,arm,held,obstacle));entry=violations.setdefault(key,dict(first=seconds,last=seconds,minimum=distance));entry['last']=seconds;entry['minimum']=min(entry['minimum'],distance)
                for first_index,(first_name,first) in enumerate(links_group.items()):
                    for second_name,second in list(links_group.items())[first_index+2:]:
                        distance=first.distance(second)
                        if distance<3-1e-5:
                            key=' / '.join((stepname,arm,'self',first_name,second_name));entry=violations.setdefault(key,dict(first=seconds,last=seconds,minimum=distance));entry['last']=seconds;entry['minimum']=min(entry['minimum'],distance)
            for firstname,first in actors['pourer'].items():
                for secondname,second in actors['transfer'].items():
                    distance=first.distance(second)
                    if distance<3:violations.setdefault(' / '.join((stepname,'arms',firstname,secondname)),dict(first=seconds,minimum=distance))
        print(stepname,'finished;',len(violations),'clearance flags',flush=True)
    initial=np.array(entries['funnel']['transform']);shift=np.linalg.norm(world['funnel'][:3,3]-initial[:3,3]);result=dict(stats=stats,check_stride=stride,sampled_scene_frames=frames,clearance_violations=violations,pours=pours,grasp_reference_errors_mm=grip_errors,stage_displacement_mm=shift);filename='replay.json' if mode=='nominal' else 'replay_'+mode+'.json';(out/'evidence'/filename).write_text(json.dumps(result,indent=2));print(stats,'stage',shift,'pours',pours,flush=True)


if __name__=='__main__':evaluate(int(sys.argv[1]) if len(sys.argv)>1 else 10,sys.argv[2] if len(sys.argv)>2 else 'nominal')
