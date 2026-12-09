import csv
import json
import math
import sys

import mujoco as mj
import numpy as np
from scipy.optimize import brentq

from layout import BASE_Z, CAR, CLOSED, FLASK, FUNNEL, GRIP_H, LIB, OPEN, OUT, PICK, RACK, SCALE, SHOULDER

model = mj.MjModel.from_xml_path(str(LIB / 'so101_arm/so101_new_calib.xml'))
data = mj.MjData(model)
site = model.site('gripperframe').id
gripper = model.body('gripper').id
limits = model.jnt_range
shoulder_offset = model.body('shoulder').pos[0] * 1000
frames = 50


def pose(joints):
    data.qpos[:] = joints
    mj.mj_kinematics(model, data)
    return data.site_xpos[site].copy()*1000, data.xmat[gripper].reshape(3, 3).copy()


flat = brentq(lambda angle: pose([0,0,0,0,angle,0])[1][2,1], -.1, .15)


def rotation(angle):
    return np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])


def base(arm):
    yaw = math.pi if arm == 'pourer' else 0.
    transform = np.eye(4)
    transform[:2,:2] = rotation(yaw)
    transform[:2,3] = SHOULDER[arm] - transform[:2,0]*shoulder_offset
    transform[2,3] = BASE_Z
    return transform


def endpoint(lift, elbow):
    centre = pose([0,lift,elbow,-lift-elbow,flat,0])[0]
    return complex(centre[0], centre[2])


zero = endpoint(0, 0)
link_one = (zero-endpoint(math.pi, 0))/2 - (zero-endpoint(0,math.pi))/2
link_two = (zero-endpoint(0,math.pi))/2
fixed = zero-link_one-link_two
reference, _ = pose([0,0,0,0,flat,0])


def ik(arm, target, roll=0., jaw=OPEN, lip=False):
    origin = base(arm)
    rel = np.array(target)-origin[:3,3]
    rel[:2] = origin[:2,:2].T @ rel[:2] - [shoulder_offset,0.]
    centre, attitude = pose([0,0,0,0,flat+roll,0])
    offset = centre-reference
    if lip:
        offset += attitude @ [74.-GRIP_H,28.,0.]
    side = reference[1]+offset[1]
    radius = np.linalg.norm(rel[:2]); radial = math.sqrt(radius**2-side**2)
    pan = math.atan2(side,radial)-math.atan2(rel[1],rel[0])
    coord = complex(radial + shoulder_offset-offset[0], rel[2]-offset[2])-fixed
    cosine = (abs(coord)**2-abs(link_one)**2-abs(link_two)**2)/(2*abs(link_one)*abs(link_two))
    if abs(cosine)>1.000000001:
        raise ValueError(('out of reach', arm, target, roll, cosine))
    options=[]
    for rad in [math.acos(np.clip(cosine,-1,1)),-math.acos(np.clip(cosine,-1,1))]:
        elbow = np.angle(link_two/link_one)-rad
        lift = np.angle((link_one+link_two*np.exp(-1j*elbow))/coord)
        elbow = math.atan2(math.sin(elbow),math.cos(elbow))
        joints = np.array([pan,lift,elbow,-lift-elbow,flat+roll,jaw]); options.append(joints)
        if np.all(joints>=limits[:,0]) and np.all(joints<=limits[:,1]):
            return joints
    raise ValueError(('joint limits',arm,target,roll,np.round(options,3)))


def smoother(fraction):
    return fraction**3*(10-15*fraction+6*fraction**2)


def centre(seat, dz=0):
    return np.array(seat)+[0.,0.,GRIP_H+dz]


class Cycle:
    def __init__(self):
        self.names = ['pourer','transfer']
        self.park = {arm: np.array([-.04 if arm=='transfer' else .04,-1.29,.55,.12,flat,OPEN]) for arm in self.names}
        self.state = {arm: self.park[arm].copy() for arm in self.names}
        self.events, self.moves = [], []

    def start(self, number):
        self.step = f's{number}'
        self.tracks = {arm: [self.state[arm].copy()] for arm in self.names}

    def time(self):
        return (len(self.tracks['pourer'])-1)/frames

    def sample(self, duration, arm=None, fun=None):
        count = max(1, math.ceil(duration*frames))
        for index in range(1,count+1):
            if arm:
                self.state[arm] = fun(smoother(index/count))
            for name in self.names:
                self.tracks[name].append(self.state[name].copy())

    def joint(self, arm, goal, duration=2.4):
        start = self.state[arm].copy()
        self.sample(max(duration,1.7*max(abs(goal-start))),arm,lambda fraction:start+(goal-start)*fraction)

    def event(self, arm, kind, obj, **rest):
        self.events.append(dict(step=self.step,arm=arm,t=self.time(),type=kind,object=obj,**rest))

    def mech(self, name, angle, seconds):
        start=self.time(); self.sample(seconds)
        self.moves.append(dict(step=self.step,name=name,t0=start,t1=self.time(),delta=angle))

    def vertical(self, arm, seat, start, end, jaw):
        self.sample(1.8,arm,lambda frac:ik(arm,centre(seat,start+(end-start)*frac),jaw=jaw))

    def change_jaw(self, arm, angle):
        goal=self.state[arm].copy(); goal[-1]=angle; self.joint(arm,goal,1.4)

    def collect(self, arm, obj, seat, fixture):
        radial=np.array(seat[:2])-SHOULDER[arm];retract=np.r_[radial/np.linalg.norm(radial)*32.,0.];rear=np.array(seat)-retract
        self.joint(arm,ik(arm,centre(rear,48)))
        self.vertical(arm,rear,48,0,OPEN);self.sample(1.6,arm,lambda fraction:ik(arm,centre(rear)+retract*fraction));self.change_jaw(arm,CLOSED)
        self.event(arm,'grasp',obj,seat=fixture); self.vertical(arm,seat,0,64,CLOSED)

    def replace(self, arm, obj, seat, fixture):
        self.joint(arm,ik(arm,centre(seat,64),jaw=CLOSED)); self.vertical(arm,seat,64,0,CLOSED)
        self.event(arm,'release',obj,seat=fixture); self.change_jaw(arm,OPEN)
        radial=np.array(seat[:2])-SHOULDER[arm];retract=np.r_[radial/np.linalg.norm(radial)*32.,0.];rear=np.array(seat)-retract
        self.sample(1.6,arm,lambda fraction:ik(arm,centre(seat)-retract*fraction));self.vertical(arm,rear,0,48,OPEN);self.joint(arm,self.park[arm])

    def transfer(self, obj, reverse=False):
        seats=[(PICK,'wheel'),(SCALE,'pan')][::(-1 if reverse else 1)]
        self.collect('transfer',obj,*seats[0]); self.replace('transfer',obj,*seats[1])

    def pour(self, obj, seat, fixture, target, receiver, move_stage=False):
        arm='pourer'; self.collect(arm,obj,seat,fixture)
        def pivot(tilt):return np.array(receiver,dtype=float)+[0.,0.,48.+40.*math.cos(tilt)]
        angle=np.deg2rad(122.)
        self.joint(arm,ik(arm,centre(seat,105),jaw=CLOSED))
        gate = np.array([0.,98.,0.]) if target=='funnel' else np.zeros(3)
        self.joint(arm,ik(arm,pivot(0)+gate,jaw=CLOSED,lip=True),3.2)
        if target=='funnel':self.sample(2.8,arm,lambda fraction:ik(arm,pivot(0)+(1-fraction)*gate,jaw=CLOSED,lip=True))
        self.event(arm,'pour_start',obj,target=target)
        self.sample(4.,arm, lambda frac: ik(arm,pivot(angle*frac),angle*frac,CLOSED,True))
        self.sample(1.); self.event(arm,'pour_end',obj,target=target)
        self.sample(4.,arm, lambda frac:ik(arm,pivot(angle*(1-frac)),angle*(1-frac),CLOSED,True))
        if target=='funnel':self.sample(2.8,arm,lambda fraction:ik(arm,pivot(0)+fraction*gate,jaw=CLOSED,lip=True))
        self.joint(arm,ik(arm,centre(seat,105),jaw=CLOSED))
        if move_stage:
            self.joint(arm,ik(arm,centre(seat,85),jaw=CLOSED)); self.mech('stage',-60,3.)
        self.replace(arm,obj,seat,fixture)

    def save(self):
        for name in self.names:
            values=np.array(self.tracks[name]); times=np.arange(len(values))/frames
            np.savetxt(OUT/'trajectories'/f'{self.step}_{name}.csv',np.column_stack((times,values)),delimiter=',',header='t,q1,q2,q3,q4,q5,q6',comments='',fmt='%.12f')

    def run(self):
        for step in range(1,9):
            self.start(step)
            if step==1:self.mech('carousel',-90.,3.)
            if step==2:self.transfer('P1')
            if step in [3,6]:
                index=int(step==6); self.pour(['developer','warm_water'][index],RACK[index],'rack',['P1','P2'][index],np.array(SCALE)+[0,0,74])
            if step in [4,7]:
                obj='P1' if step==4 else 'P2'; self.pour(obj,SCALE,'pan','funnel',np.array(FUNNEL)+[0,0,104],step==7); self.transfer(obj,True)
            if step==5:
                self.mech('carousel',90.,3.); self.mech('auger',360.,4.); self.mech('carousel',90.,3.); self.transfer('P2')
            if step==8:self.sample(1.)
            self.save()
        (OUT/'process.json').write_text(json.dumps(dict(objects=dict(P1='cup1',P2='cup2',developer='dev',warm_water='water',funnel='funnel'),events=self.events,mechanisms=self.moves),indent=2))


if __name__=='__main__':
    Cycle().run()
