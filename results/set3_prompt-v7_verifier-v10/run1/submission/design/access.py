import csv
import json
from collections import defaultdict
import fcl
from geometry import ASSEMBLY, MESHES, OUT, ROOT, arm_geometry, triangles, placed
from layout import BASE, np, rz, transform
from replay import Collider

def run():
    catalog=json.loads((ROOT/'library/library_manifest.json').read_text())['parts'];steps=json.loads((OUT/'assembly_sequence.json').read_text())['steps'];instances={r['id']:r for r in ASSEMBLY['instances']};entries=list(csv.DictReader((OUT/'fasteners.csv').open()));schedule={r['id']:r for r in entries}
    world={};worldkeys={};coll=Collider();scope=defaultdict(list);records=[];scope['bench'].append('table');coll.place('table','environment/folding_table_6ft_top',np.eye(4))
    for key,item in instances.items():
        frame=np.array(item['transform']);world[key]=frame;worldkeys[key]=item['part'];coll.place(key,item['part'],frame)
    root=OUT/'trajectories';armkeys={}
    for arm in BASE:
        q=np.loadtxt(root/f's1_{arm}.csv',delimiter=',',skiprows=1,max_rows=1)[1:];armkeys['arm:'+arm]=[]
        for idx,(part,frame,_) in enumerate(arm_geometry(arm,q,BASE[arm])):
            key=arm+':geom'+str(idx);coll.place(key,part,frame);armkeys['arm:'+arm].append(key)
    def collisions(tool,xf,ids,low,high):
        coll.place('@tool',tool,xf);obj,minimum,maximum=coll.entries['@tool'];indices=np.flatnonzero(((high>=minimum)&(low<=maximum)).all(1));return [ids[idx] for idx in indices if fcl.collide(obj,coll.entries[ids[idx]][0])]
    for step in steps:
        items=scope[step['scope']];
        if 'mount' in step:items.extend(scope[step['mount']])
        for ident in step['add']:
            if ident in schedule:
                spec=catalog[worldkeys[ident]];rec=schedule[ident]['receiver'];keysize=spec['hex_key'];tool='tools/hex_key_'+{2.5:'2p5',3.:'3',4.:'4'}[keysize]+'mm';frame=world[ident];axis=frame[:3,2]
                receiver_top=world[rec][:3,3];rtype=schedule[ident]['receiver_type']
                if rtype in ('nut','nyloc'):receiver_top=receiver_top+world[rec][:3,2]*catalog[worldkeys[rec]]['height']
                elif 'horn' in worldkeys[rec]:receiver_top=receiver_top+world[rec][:3,2]*4.5
                elif worldkeys[rec].endswith('load_cell_1kg_bar') and axis[2]>0:receiver_top=receiver_top+[0,0,12.7]
                engage=spec['length']-(frame[:3,3]-receiver_top)@axis
                obstacles=list(items);lo=np.asarray([coll.entries[k][1] for k in obstacles]).reshape(-1,3);hi=np.asarray([coll.entries[k][2] for k in obstacles]).reshape(-1,3)
                angles=np.arange(0,360,6.);available=np.ones(len(angles),bool);blocked=defaultdict(int)
                for index,degrees in enumerate(angles):
                    xf=frame@transform([0,0,spec['head_h']-spec['socket_depth']+max(engage,0)],rz(degrees))
                    hits=collisions(tool,xf,obstacles,lo,hi)
                    if hits:
                        available[index]=False
                        for h in hits:blocked[h]+=1
                doubled=np.tile(available,2);longest=runlen=0
                for yes in doubled:runlen=runlen+1 if yes else 0;longest=max(longest,runlen)
                arc=360 if available.all() else max(0,min(360,(longest-1)*6))
                reach=spec['head_h']-spec['socket_depth']+max(engage,0)
                radius=np.max(np.linalg.norm(triangles(tool).vertices[:,:2],axis=1))
                def safe_interval(left,right,angular,angle=0,depth=0):
                    middle=(left+right)/2;travel=0 if angular else middle;degrees=middle if angular else angle
                    xf=frame@transform([0,0,reach+travel],rz(degrees));coll.place('@tool',tool,xf);obj,minimum,maximum=coll.entries['@tool'];motion=2*radius*np.sin(np.deg2rad(right-left)/4) if angular else (right-left)/2
                    possibles=np.flatnonzero(((hi>=minimum-motion)&(lo<=maximum+motion)).all(1));certified=True
                    for item in possibles:
                        distance=fcl.distance(obj,coll.entries[obstacles[item]][0]);
                        if distance<=1e-6:return False
                        if distance<=motion+.00001:certified=False;break
                    if certified:return True
                    if depth>=13:return False
                    return safe_interval(left,middle,angular,angle,depth+1) and safe_interval(middle,right,angular,angle,depth+1)
                axial_range=np.max(np.where(axis>=0,hi,lo)@axis)-axis@frame[:3,3]+2 if len(hi) else 2
                result=None;continuous=False
                for index,start in enumerate(angles):
                    if not all(available[(index+np.arange(11))%len(angles)]):continue
                    if not safe_interval(start,start+60,True):continue
                    continuous=True
                    if safe_interval(0,max(2,axial_range),False,start) and safe_interval(0,max(2,axial_range),False,start+60):result=float(start);break
                records.append(dict(id=ident,scope=step['scope'],engagement_to_face_mm=round(float(engage),3),best_sampled_swing_deg=arc,certified_sixty_deg=continuous,clear_axial_in_and_out_arc_start_deg=result,blockers=dict(blocked)))
            items.extend(armkeys.get(ident,[ident]))
    return dict(angle_increment_deg=6,test='Real short-leg key at first thread contact. Each certified interval is subdivided until an FCL distance lower bound exceeds the maximum rigid point motion. Axial insertion and withdrawal checked at the arc endpoints. Excludes the screw itself. Not a nut retention or part insertion test.',screws=records)

if __name__=='__main__':
    result=run();poor=[r for r in result['screws'] if r['best_sampled_swing_deg']<60];print('under 60 degrees',[(r['id'],r['best_sampled_swing_deg']) for r in poor]);(OUT/'tool_report.json').write_text(json.dumps(result,indent=2)+'\n')
