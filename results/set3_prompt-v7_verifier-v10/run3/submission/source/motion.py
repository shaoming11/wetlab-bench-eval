import csv
import json
import numpy as np
from kinematics import *
from layout import *


sample_rate = 50
pitch_home = .5
open_angle = .24
park = {'transfer':np.array([1.35,-1.05,.76,.52,roll_home,open_angle]),'pourer':np.array([-1.30,-1.05,.76,.52,roll_home,open_angle])}
seats = {'P1':'turntable','P2':'turntable','developer':'rack','warm_water':'rack'}
station = {'developer': rack[0], 'warm_water': rack[2], 'P1':pick, 'P2':pick}
axis = forward('pourer', [0,0,0,pitch_home,roll_home,0])[:3,:3].T @ [0,0,1]


def seat_pose(arm, xyz, height, jaw):
    return ik(arm,xyz+[0,0,grip_height+height],pitch_home,jaw=jaw)[0]


def lip_pose(arm, destination, pitch, roll):
    frame = forward(arm,[0,0,0,pitch,roll,0]); gravity = frame[:3,:3].T @ [0,0,-1]
    downhill = gravity - axis * (axis @ gravity)
    downhill /= np.linalg.norm(downhill)
    lip = grip_offset + (74-grip_height)*axis + 28*downhill
    return ik(arm,destination,pitch,roll,0,point=lip)[0]


class Cycle:
    def __init__(self):
        self.q={name:values.copy() for name,values in park.items()}; self.events=[]; self.mechanisms=[]

    def start(self, number):
        self.step='s'+str(number); self.path={name:[values] for name,values in self.q.items()}

    def move(self, arm, values, seconds=None):
        initial=self.q[arm]; seconds=seconds or max(.8,1.8*np.max(abs(values-initial))**(1/3))
        count=int(np.ceil(seconds*sample_rate)); fraction=np.arange(1,count+1)/count
        ease=fraction**3*(10-15*fraction+6*fraction**2)
        for name in self.path:
            self.path[name].extend((self.q[name]+ease[:,None]*(values-initial)) if arm==name else [self.q[name]]*count)
        self.q[arm]=values.copy()

    def time(self): return (len(self.path['pourer'])-1)/sample_rate

    def record(self,arm,kind,obj,**kwargs): self.events.append(dict(step=self.step,arm=arm,t=self.time(),type=kind,object=obj,**kwargs))

    def mechanism(self,name,delta,seconds):
        start=self.time(); self.move('pourer',self.q['pourer'],seconds)
        self.mechanisms.append(dict(step=self.step,name=name,t0=start,t1=self.time(),delta=delta))

    def take(self,arm,obj,xyz,seat):
        entrance=xyz+np.r_[near_direction(arm,xyz)*27,0];
        for dest,height,jaw in [(entrance,76,open_angle),(entrance,0,open_angle),(xyz,0,open_angle),(xyz,0,0)]: self.move(arm,seat_pose(arm,dest,height,jaw))
        self.record(arm,'grasp',obj,seat=seat)
        for height in [12,96]: self.move(arm,seat_pose(arm,xyz,height,0))

    def leave(self,arm,obj,xyz,seat):
        for height in [96,12,0]: self.move(arm,seat_pose(arm,xyz,height,0))
        self.record(arm,'release',obj,seat=seat)
        entrance=xyz+np.r_[near_direction(arm,xyz)*27,0];
        for dest,height,jaw in [(xyz,0,open_angle),(entrance,0,open_angle),(entrance,76,open_angle)]: self.move(arm,seat_pose(arm,dest,height,jaw))

    def transfer(self,obj,reverse=False):
        start,end=(scale,pick) if reverse else (pick,scale)
        source,dest=('pan','turntable') if reverse else ('turntable','pan')
        self.take('transfer',obj,start,source); self.leave('transfer',obj,end,dest)
        if self.step!='s7':self.move('transfer',park['transfer'])

    def pour(self,obj,target):
        arm='pourer'; to_flask=target=='funnel'; home=scale if to_flask else station[obj]; seat='pan' if to_flask else 'rack'
        self.take(arm,obj,home,seat)
        dest=fill.copy() if to_flask else scale.copy(); dest[2]=(funnel_z if to_flask else scale[2]+74)+82
        pitch=-.26 if to_flask else .20
        rolls=np.linspace(roll_home+.27,1.02+np.pi/2,13)
        corridor=[(np.array([3.,124.,242.]),.42),(np.array([12.,108.,335.]),.08),(np.array([32.,89.,369.]),-.15)] if to_flask else [(home+[0,22,174],.5),(np.array([143.,146.,225.]),.5),(np.array([61.,133.,237.]),.47)]
        for point,attitude in corridor:self.move(arm,ik(arm,point,attitude,jaw=0)[0])
        self.move(arm,lip_pose(arm,dest+[0,0,12],pitch,rolls[0]))
        self.move(arm,lip_pose(arm,dest,pitch,rolls[0])); self.record(arm,'pour_start',obj,target=target)
        for roll in rolls[1:]: self.move(arm,lip_pose(arm,dest,pitch,roll),.92)
        self.move(arm,self.q[arm],1.0); self.record(arm,'pour_end',obj,target=target)
        for roll in rolls[-2::-1]: self.move(arm,lip_pose(arm,dest,pitch,roll),.92)
        self.move(arm,lip_pose(arm,dest+[0,0,12],pitch,rolls[0]));
        for point,attitude in corridor[::-1]:self.move(arm,ik(arm,point,attitude,jaw=0)[0])
        self.move(arm,seat_pose(arm,home,96,0))
        if obj=='P2': self.mechanism('stage',120,2.4)
        self.leave(arm,obj,home,seat); self.move(arm,park[arm])

    def save(self):
        for arm,samples in self.path.items():
            matrix=np.column_stack([np.arange(len(samples))/sample_rate,samples]); np.savetxt(root/f'submission/trajectories/{self.step}_{arm}.csv',matrix,delimiter=',',header='t,q1,q2,q3,q4,q5,q6',comments='',fmt='%.10f')


def generate():
    cycle=Cycle()
    for step in range(1,9):
        cycle.start(step)
        if step==1: cycle.mechanism('carousel',90,1.8)
        if step==2: cycle.transfer('P1')
        if step==3: cycle.pour('developer','P1')
        if step==4: cycle.pour('P1','funnel'); cycle.transfer('P1',True)
        if step==5: cycle.mechanism('carousel',-90,1.8); cycle.mechanism('auger',-360,3); cycle.mechanism('carousel',-90,1.8); cycle.transfer('P2')
        if step==6: cycle.pour('warm_water','P2')
        if step==7: cycle.pour('P2','funnel'); cycle.transfer('P2',True)
        if step==8:
            for name in park: cycle.move(name,park[name])
        cycle.save()
    objects={key:key for key in ['P1','P2','developer','warm_water','funnel']}
    (root/'submission/process.json').write_text(json.dumps(dict(objects=objects,events=cycle.events,mechanisms=cycle.mechanisms),indent=2))


if __name__=='__main__': generate()
