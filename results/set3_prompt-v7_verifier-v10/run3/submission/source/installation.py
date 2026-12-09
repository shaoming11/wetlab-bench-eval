import csv
from collections import defaultdict,Counter
from replay import Piece
from scene import *
from motion import park


def run():
    manifest=json.loads((root/'library/library_manifest.json').read_text())['parts'];sequence=json.loads((out/'assembly_sequence.json').read_text())['steps'];schedule={row['id']:row for row in csv.DictReader((out/'fasteners.csv').open())};scopes=defaultdict(list);records={};tools={};shapes={};additions=Counter();nut_results={}
    for row in entries.values():
        name=row['id'];partkey=row['part'];solid=mesh(partkey) if partkey not in manifest or 'fasteners/' not in partkey else trimesh.load(root/'library'/(partkey+'.stl'));body=Piece(solid);body.place(np.array(row['transform']));shapes[name]=body
    for arm in bases:
        for link,solid in links().items():
            body=Piece(solid);body.place(fk(park[arm],bases[arm])[link]);shapes['arm:'+arm+'/'+link]=body
    table=Piece(trimesh.load(root/'library/environment/folding_table_6ft_top.stl'));shapes['table']=table;scopes['bench'].append('table')
    for key in ('hex_key_2p5mm','hex_key_3mm','hex_key_4mm','nut_driver_5p5mm','nut_driver_8mm'):
        tools[key]=Piece(trimesh.load(root/'library/tools'/(key+'.stl')))
    for entry in sequence:
        scope=entry['scope'];present=scopes[scope]
        if entry.get('mount'):present.extend(scopes[entry['mount']]);
        for ident in entry['add']:
            additions[ident]+=1
            if ident.startswith('arm:'):present.extend(name for name in shapes if name.startswith(ident+'/'));continue
            if ident not in schedule:present.append(ident);continue
            row=schedule[ident];part=manifest[entries[ident]['part']];base=np.array(entries[ident]['transform']);wrench=tools[{2.5:'hex_key_2p5mm',3:'hex_key_3mm',4:'hex_key_4mm'}[part['hex_key']]];heights=[0.,2.,4.,part['length'],part['length']+22];safe={};witness={};blockers=Counter()
            candidates=[int(angle) for angle in range(0,360,5)]
            for angle in candidates:
                rotation=pose(yaw=angle);reachable=True
                for height in heights:
                    wrench.place(base@pose(z=part['head_h']-part['socket_depth']+height)@rotation)
                    for obstacle in present:
                        if wrench.distance(shapes[obstacle])<.015:reachable=False;blockers[obstacle]+=1;break
                    if not reachable:break
                safe[angle]=reachable
            if all(safe.values()):longest=360;start=0
            else:
                longest=0;start=None
                for angle in candidates:
                    length=0
                    if safe[angle]:
                        while length+5<=355 and safe[(angle+length+5)%360]:length+=5
                    if length>longest:longest=length;start=angle
            records[ident]=dict(sampled_swing_deg=longest,start_deg=start,blockers=dict(blockers))
            if row['nut_retention']=='driver':
                nut=row['receiver'];axis=np.array(entries[nut]['transform']);driver=tools['nut_driver_5p5mm' if part['d']==3 else 'nut_driver_8mm'];conflicts=set();tip=manifest[entries[nut]['part']]['height'];
                for lift in [0,2,6,15,40]:
                    driver.place(axis@pose(z=lift));
                    for obstacle in present:
                        if obstacle!=nut and driver.distance(shapes[obstacle])<.015:conflicts.add(obstacle)
                nut_results[ident]=sorted(conflicts)
            present.append(ident)
    expected=set(entries)|{'arm:pourer','arm:transfer'}; coverage=dict(missing=sorted(expected-set(additions)),extra=sorted(set(additions)-expected),duplicates=[name for name,count in additions.items() if count!=1]);result=dict(sequence=coverage,sampled_angle_pitch_deg=5,keys=records,nut_driver_obstacles=nut_results);(out/'evidence/installation.json').write_text(json.dumps(result,indent=2));print('below 60 degrees:',{key:record for key,record in records.items() if record['sampled_swing_deg']<60},'driver',nut_results,flush=True)


if __name__=='__main__':run()
