from collections import defaultdict

import numpy as np

import benchcad as cad


def reorder():
    steps=cad.sequence;items=cad.instances;railnames=[name for name,item in items.items() if 'extrusion' in item['part']];locations=defaultdict(list);along={}
    for rail in railnames:
        pose=np.array(items[rail]['transform']);along[rail]=pose[:3,0]
        for name,item in items.items():
            if not name.endswith('_T'):continue
            point=(np.linalg.inv(pose)@np.array(item['transform']))[:3,3]
            if 0<point[0]<400 and max(abs(point[1:]))<=8.201:locations[rail].append((float(point[0]),name))
    stashed={name for group in locations.values() for _,name in group};assert stashed=={name for name in items if name.endswith('_T')}
    def add(name,scope,direction):return dict(name='Fit '+name,scope=scope,add=[name],insert_dir={name:list(direction)})
    def mount(name,scope,direction):return dict(name='Mount '+name,scope=scope,mount=name,add=[],insert_dir={name:list(direction)})
    new=[];down=[0,0,-1]
    for rail in railnames:
        module=rail+'_preload';new.append(add(rail,module,down))
        for _,name in sorted(locations[rail],reverse=True):new.append(add(name,module,along[rail]))
        new.append(mount(module,'bench',down))
    for step in steps:
        name=next(iter(step['add']),None)
        if name in stashed or name in railnames:continue
        if name and name.startswith(('carouselear','stageear')) and name.endswith('_N'):step['insert_dir'][name]=[0,1 if '0_' in name else -1,0]
        if name and name.startswith('scalecap') and name.endswith('_N'):step['insert_dir'][name]=[1 if '0_' in name else -1,0,0]
        new.append(step)
    for prefix,rotor,sub,axis in [('carousel','wheel','bench',down),('stage','swing','bench',down),('meter','meter_screw','metering_unit',[-1,0,0])]:
        horn='auger_horn' if prefix=='meter' else prefix+'_horn';names=[horn,'meter_dog' if prefix=='meter' else rotor]+[prefix+'disc'+str(index) for index in range(4)];unit=prefix+'_rotor'
        if prefix=='meter':names.extend(['dogpin_N',rotor,'dogpin'])
        index=next(pos for pos,step in enumerate(new) if rotor in step['add']);original=new[index];group=[add(name,unit,down if prefix!='meter' else [-1,0,0]) for name in names];group.append(mount(unit,sub,axis))
        if prefix=='meter':
            for item in group:
                if 'dogpin' in item['add']:item['insert_dir']['dogpin']=[0,0,-1]
        new[:]=[step for step in new if not(set(step['add'])&set(names)) or step is original];index=new.index(original);new[index:index+1]=group
    live=['live_shoe','scale_bar','pan','liveshoe0_N','liveshoe0','liveshoe1_N','liveshoe1'];marker=next(step for step in new if 'scale_bar' in step['add']);new[:]=[step for step in new if not set(step['add']).intersection(live) or step is marker];index=new.index(marker);new[index:index+1]=[add(name,'weighing_head',[0,0,1] if name.endswith('_N') else down) for name in live]+[mount('weighing_head','bench',down)]
    def move_before(names,other):
        subset=[step for step in new if set(step['add']).intersection(names)];new[:]=[step for step in new if step not in subset];index=next(pos for pos,step in enumerate(new) if other in step['add']);new[index:index]=subset
    for step in new:
        if step['scope']=='metering_unit':step['scope']='bench'
        for name in step['add']:
            if name.startswith('tubetab') and name.endswith('_N'):step['insert_dir'][name]=[0,1 if name.startswith('tubetab0') else -1,0]
    new[:]=[step for step in new if step.get('mount')!='metering_unit'];move_before({'metertab0','metertab1'},'auger_motor');move_before({'cup1','cup2','cup3','cup4'},'meter_body');move_before({'flask'},'funnel_yoke')
    cad.sequence[:]=new
