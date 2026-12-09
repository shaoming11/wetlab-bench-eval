import json
from reach import *


OUT=ROOT/'submission'; RATE=50
PARK={'pourer':np.array([1.38,-.75,1.05,-.30,ROLL,.40]),'transfer':np.array([-1.4,-.75,1.05,-.30,ROLL,.40])}
NAMES={'P1':'cup_P1','P2':'cup_P2','developer':'developer','warm_water':'warm_water','funnel':'funnel'}
SEATID={'pick':'carousel_rotor','scale':'scale_pan','developer':'rack','warm_water':'rack'}
EVENTS=[]; MECHANISMS=[]


class Step:
    def __init__(self,index):
        self.name='s'+str(index); self.samples={arm:[state.copy()] for arm,state in PARK.items()}

    def now(self):return (len(self.samples['pourer'])-1)/RATE

    def move(self,arm,goal,seconds=None):
        start=self.samples[arm][-1];diff=goal-start
        duration=seconds or max(1.0,2*np.max(np.abs(diff)))
        count=max(1,int(np.ceil(RATE*duration)));phase=np.arange(1,count+1)/count;ease=phase**3*(10-15*phase+6*phase**2)
        for name,entries in self.samples.items():
            entries.extend(start+ease[:,None]*diff if name==arm else [entries[-1]]*count)

    def pause(self,seconds):self.move('transfer',self.samples['transfer'][-1],seconds)

    def drive(self,name,delta,seconds):
        begin=self.now();self.pause(seconds);MECHANISMS.append(dict(step=self.name,name=name,t0=begin,t1=self.now(),delta=delta))

    def event(self,arm,kind,key,**extra):EVENTS.append(dict(step=self.name,arm=arm,t=self.now(),type=kind,object=key,**extra))

    def waypoint(self,arm,point,opening,tilt=0):
        goal=pose(arm,point,opening=opening,tilt=tilt,seed=self.samples[arm][-1]);self.move(arm,goal)

    def seat(self,arm,key,station,pick):
        point=np.array(SEATS[station])+[0,0,37];hover=point+[0,0,100];before=.40 if pick else 0.;after=0. if pick else .40
        self.waypoint(arm,hover,before);self.waypoint(arm,point,before);self.waypoint(arm,point,after);self.event(arm,'grasp' if pick else 'release',key,seat=SEATID[station]);self.waypoint(arm,hover,after)

    def transfer(self,key,first,second):
        self.seat('transfer',key,first,True);self.seat('transfer',key,second,False);self.move('transfer',PARK['transfer'])

    def pour(self,key,station,target):
        arm='pourer'; self.seat(arm,key,station,True)
        rim=np.array(SEATS['scale'])+[0,0,74] if target!='funnel' else np.array([20.,-15.,269.])
        def aimed(degs):
            angle=np.deg2rad(degs);point=rim+[0,0,60.];offset=37*np.sin(angle)+28*np.cos(angle)
            for repeat in range(4):
                joints=pose(arm,point,tilt=degs,opening=0.,seed=self.samples[arm][-1]);_,basis=fk(joints);forward=rot('z',YAW[arm])@basis[:,0];side=np.cross([0,0,1],forward);point[:2]=rim[:2]+side[:2]*offset
            return joints
        if target=='funnel':self.waypoint(arm,[-43,60,321],0.)
        self.move(arm,aimed(0))
        for angle in [25,50,75,95,112]:
            self.move(arm,aimed(angle))
            if angle==95:self.event(arm,'pour_start',key,target=target)
        self.pause(.8);self.event(arm,'pour_end',key,target=target)
        for angle in [75,40,0]:self.move(arm,aimed(angle))
        if target=='funnel':self.waypoint(arm,[-43,60,321],0.)
        if key=='P2':self.drive('stage',90,2)
        self.seat(arm,key,station,False);self.move(arm,PARK[arm])

    def save(self):
        for arm,samples in self.samples.items():
            np.savetxt(OUT/'trajectories'/f'{self.name}_{arm}.csv',np.c_[np.arange(len(samples))/RATE,samples],delimiter=',',fmt='%.10f',header='t,q1,q2,q3,q4,q5,q6',comments='')


def main():
    for index in range(1,9):
        step=Step(index)
        if index==1:step.drive('carousel',90,2)
        if index==2:step.transfer('P1','pick','scale')
        if index==3:step.pour('developer','developer','P1')
        if index==4:step.pour('P1','scale','funnel');step.transfer('P1','scale','pick')
        if index==5:step.drive('carousel',-90,2);step.drive('auger',360,2);step.drive('carousel',-90,2);step.transfer('P2','pick','scale')
        if index==6:step.pour('warm_water','warm_water','P2')
        if index==7:step.pour('P2','scale','funnel');step.transfer('P2','scale','pick')
        if index==8:step.pause(1)
        step.save();print(step.name,step.now(),flush=True)
    (OUT/'process.json').write_text(json.dumps({'objects':NAMES,'events':EVENTS,'mechanisms':MECHANISMS},indent=2)+'\n')


if __name__=='__main__':main()
