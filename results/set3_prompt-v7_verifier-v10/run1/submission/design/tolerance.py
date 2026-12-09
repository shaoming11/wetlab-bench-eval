import itertools
import json
from scipy.spatial.transform import Rotation
from geometry import ASSEMBLY, arm_geometry
from replay import Collider, fcl
from layout import BASE, GRIP_H, OUT, PICK, SCALE, forward, np, rz, transform

def run():
    process=json.loads((OUT/'process.json').read_text());objects=process['objects'];initial={it['id']:np.array(it['transform']) for it in ASSEMBLY['instances']}
    event_poses=[];worst_seat=[0,None];worst_grip=[0,None];worst_lip=[0,None]
    for step in range(1,9):
        sid=f's{step}';events=[ev for ev in process['events'] if ev['step']==sid]; records=[]
        for arm in BASE:
            data=np.loadtxt(OUT/'trajectories'/f'{sid}_{arm}.csv',delimiter=',',skiprows=1)
            for ev in [e for e in events if e['arm']==arm]:
                angles=data[round(ev['t']*50),1:];records.append((ev,forward(arm,angles),angles))
        event_poses.append(sorted(records,key=lambda item:item[0]['t']))
    tolerances=[(0,0,0)]+list(itertools.product([-2.,2.],[-2.,2.],[-.5,.5]))
    for pair in itertools.product(tolerances,repeat=2):
        offsets={};pos={key:initial[val].copy() for key,val in objects.items()};held={}
        for arm,error in zip(['pourer','transfer'],pair):
            pivot=BASE[arm][:3,3];rot=rz(error[2]);offsets[arm]=transform(pivot-rot@pivot+[error[0],error[1],0],rot)
        for number,records in enumerate(event_poses,1):
            if number in (2,5):pos['P1' if number==2 else 'P2'][:3,3]=PICK
            for ev,nominal,joints in records:
                arm=ev['arm'];obj=ev['object'];pose=offsets[arm]@nominal;detail=[pair,number,ev['t'],arm,obj]
                if ev['type']=='grasp':
                    rel=np.linalg.inv(pose)@pos[obj];held[arm]=rel
                    center=rel@np.array([0,0,GRIP_H,1.]);gap=abs(center[0]);
                    if gap>worst_grip[0]:
                        worst_grip=[gap,detail];witness=(arm,joints.copy(),offsets[arm].copy(),pos[obj].copy())
                elif ev['type']=='release':
                    pos[obj]=pose@held.pop(arm)
                    target=SCALE if ev['seat']=='pan' else PICK if ev['seat']=='wheel' else initial[objects[obj]][:3,3]
                    offset=np.linalg.norm((pos[obj][:3,3]-target)[:2]);
                    if offset>worst_seat[0]:worst_seat=[offset,detail]
                elif ev['type']=='pour_end':
                    cup=pose@held[arm];up=cup[:3,2];projected=np.array([0.,0.,-1.])+up*up[2];projected/=np.linalg.norm(projected)
                    lip=cup[:3,3]+74*up+28*projected;dest=pos[ev['target']][:3,3];offset=np.linalg.norm((lip-dest)[:2])
                    if offset>worst_lip[0]:worst_lip=[offset,detail]
    arm,joints,delta,cup=witness; geometry=arm_geometry(arm,joints,delta@BASE[arm]);coll=Collider();coll.place('cup','labware/beaker_100mL_PP_EISCO',cup);gaps={}
    for key,frame,body in geometry[-2:]:
        coll.place('jaw',key,frame);gaps[key]=float(fcl.distance(coll.entries['jaw'][0],coll.entries['cup'][0]));del coll.entries['jaw']
    return dict(cases=len(tolerances)**2,max_axis_grasp_offset_mm=worst_grip,witness_jaw_surface_gaps_mm=gaps,max_release_center_offset_mm=worst_seat,max_pour_end_lip_error_mm=worst_lip,scale_radial_play_mm=1.9)

if __name__=='__main__':
    result=run();print(result);(OUT/'tolerance_report.json').write_text(json.dumps(result,indent=2)+'\n')
