import json
from layout import BASE, CENTRE, DATA, DEV, FILL, FUNNEL, GRIP_H, MODEL, OUT, PICK, SCALE, SITE, UP_ROLL, WATER, forward, mujoco, np, solve

DT = .02
PARK = {'pourer':solve('pourer',np.array([203.,121.,258.])), 'transfer':solve('transfer',np.array([-179.,130.,255.]))}
SEATS = {'index':'wheel','weigh':'pan','stock':'rack'}
events, mechanisms = [], []

class Step:
    def __init__(self, number):
        self.name = 's'+str(number)
        self.samples = {arm:[pose] for arm,pose in PARK.items()}

    @property
    def time(self):
        return round((len(self.samples['pourer'])-1)*DT,2)

    def move(self, arm, end, duration=None):
        start = self.samples[arm][-1]
        if duration is None:
            duration = max(.75,2.2*max(abs(end-start)))
        count = int(np.ceil(duration/DT))
        phase = np.arange(1,count+1)/count
        weight = phase**4*(35+phase*(-84+phase*(70-20*phase)))
        self.samples[arm].extend(start+weight[:,None]*(end-start))
        other = 'transfer' if arm=='pourer' else 'pourer'
        self.samples[other].extend([self.samples[other][-1]]*count)

    def pause(self, seconds):
        self.move('transfer',self.samples['transfer'][-1],seconds)

    def mech(self,name,seconds,delta):
        mechanisms.append(dict(step=self.name,name=name,t0=self.time,t1=round(self.time+seconds,2),delta=delta))
        self.pause(seconds)

    def event(self,arm,action,obj,**extra):
        events.append(dict(step=self.name,t=self.time,arm=arm,type=action,object=obj,**extra))

    def point(self,arm,point,rise,jaw,side=0.):
        nominal = solve(arm,point+[0,0,rise],jaw=jaw)
        lateral = forward(arm,nominal)[:3,0]
        self.move(arm,solve(arm,point+[0,0,rise]+lateral*side,jaw=jaw))

    def pickup(self,arm,obj,point,seat):
        self.point(arm,point,GRIP_H+100,.24,-8)
        self.point(arm,point,GRIP_H,.24,-8)
        self.point(arm,point,GRIP_H,0)
        self.event(arm,'grasp',obj,seat=seat)
        self.point(arm,point,GRIP_H+100,0)

    def setdown(self,arm,obj,point,seat):
        self.point(arm,point,GRIP_H+100,0)
        self.point(arm,point,GRIP_H,0)
        self.event(arm,'release',obj,seat=seat)
        self.point(arm,point,GRIP_H,.24,-8)
        self.point(arm,point,GRIP_H+100,.24,-8)
        if arm=='pourer' and obj=='warm_water':self.point(arm,DEV,GRIP_H+125,.24,-8)
        self.move(arm,PARK[arm])

    def pour(self,obj,target,point):
        arm='pourer'
        def tip(degrees):
            angle = np.deg2rad(degrees)
            rim = point + [0,0,27+74*max(0,np.cos(angle))]
            self.move(arm,solve(arm,rim,roll=UP_ROLL-angle,jaw=0,lip=True))
        angles=[0,20,40,60,80,95,115,128]
        if target=='funnel':self.move(arm,solve(arm,np.array([254.,115.,365.]),jaw=0))
        tip(0)
        self.event(arm,'pour_start',obj,target=target)
        for angle in angles[1:]: tip(angle)
        self.pause(1.)
        self.event(arm,'pour_end',obj,target=target)
        for angle in angles[-2::-1]: tip(angle)
        if target=='funnel':self.move(arm,solve(arm,np.array([254.,115.,365.]),jaw=0))

    def carry(self,obj,point,seat,dest,destseat):
        self.pickup('transfer',obj,point,seat)
        self.setdown('transfer',obj,dest,destseat)

    def write(self):
        times=np.arange(len(self.samples['transfer']))*DT
        for arm,poses in self.samples.items():
            np.savetxt(OUT/'trajectories'/f'{self.name}_{arm}.csv',np.column_stack((times,poses)),fmt='%.11f',delimiter=',',header='t,q1,q2,q3,q4,q5,q6',comments='')

def generate():
    for number in range(1,9):
        step=Step(number)
        if number==1: step.mech('carousel',2.,-90.)
        if number in (2,5):
            if number==5:
                step.mech('carousel',2.,90.)
                step.mech('auger',3.,360.)
                step.mech('carousel',2.,90.)
            step.carry('P1' if number==2 else 'P2',PICK,'wheel',SCALE,'pan')
        if number in (3,6):
            obj,point,meas=('developer',DEV,'P1') if number==3 else ('warm_water',WATER,'P2')
            step.pickup('pourer',obj,point,'rack')
            step.pour(obj,meas,SCALE+[0,0,74.])
            step.setdown('pourer',obj,point,'rack')
        if number in (4,7):
            obj='P1' if number==4 else 'P2'
            step.pickup('pourer',obj,SCALE,'pan')
            step.pour(obj,'funnel',FUNNEL)
            step.point('pourer',SCALE,GRIP_H+110,0)
            if number==7: step.mech('stage',3.,115.)
            step.setdown('pourer',obj,SCALE,'pan')
            step.carry(obj,SCALE,'pan',PICK,'wheel')
        if number==8: step.pause(.8)
        step.write()
    objmap={'P1':'measure_1','P2':'measure_2','developer':'developer_cup','warm_water':'water_cup','funnel':'funnel'}
    (OUT/'process.json').write_text(json.dumps(dict(objects=objmap,events=events,mechanisms=mechanisms),indent=2)+'\n')

if __name__=='__main__': generate()
