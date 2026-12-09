from itertools import product
from replay import Piece
from scene import *


def test():
    process=json.loads((out/'process.json').read_text());results=[];cup=Piece(mesh(entries['P1']['part']));
    for event in [item for item in process['events'] if item['type']=='grasp']:
        arm=event['arm'];step=event['step'];time=event['t'];trajectory=np.loadtxt(out/'trajectories'/f'{step}_{arm}.csv',delimiter=',',skiprows=1);q=trajectory[round(time*50),1:];seat=event['seat'];
        if seat=='pan':location=scale
        elif seat=='turntable':location=pick
        else:location=rack[0] if event['object']=='developer' else rack[2]
        cup.place(pose(*location));nominal=[];extreme={};
        for jaw in design['arms'][arm]['jaws']:
            finger=Piece(mesh(jaw['part']));link='moving_jaw_so101_v1' if jaw['link']=='moving_jaw' else 'gripper';mount=np.array(jaw['transform']);nominal_pose=fk(q,bases[arm])[link]@mount;finger.place(nominal_pose);nominal.append(finger.distance(cup));gaps=[]
            for dx,dy,yaw in product([-2.,0.,2.],[-2.,0.,2.],[-.5,0.,.5]):
                perturbed=pose(dx,dy)@bases[arm]@pose(yaw=yaw);finger.place(fk(q,perturbed)[link]@mount);gaps.append([finger.distance(cup),dx,dy,yaw])
            extreme[jaw['link']]=max(gaps,key=lambda item:item[0]);
        results.append(dict(step=step,arm=arm,object=event['object'],nominal_gap_mm=nominal,max_gap_and_dx_dy_yaw=extreme))
    (out/'evidence/grasps.json').write_text(json.dumps(results,indent=2));print('worst grasp clearance',max(finding[0] for row in results for finding in row['max_gap_and_dx_dy_yaw'].values()))


if __name__=='__main__':test()
