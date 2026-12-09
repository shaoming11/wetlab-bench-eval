from collections import defaultdict
import numpy as np

def build(instances,original):
    source={ident:step for step in original for ident in step['add']};used=set();output=[]
    def put(ident,scope='bench',travel=None):
        assert ident not in used,ident
        record=source[ident];vec=list(record['insert_dir'][ident] if travel is None else travel)
        output.append(dict(name='Install '+ident,scope=scope,add=[ident],insert_dir={ident:vec}));used.add(ident)
    def mount(name,travel=(0,0,-1)):
        output.append(dict(name='Mount '+name,scope='bench',mount=name,add=[],insert_dir={name:list(travel)}))
    def position(ident):return np.array(instances[ident]['transform'])[:3,3]
    rails=[key for key,val in instances.items() if '2020_extrusion' in val['part']];nuts=defaultdict(list)
    for ident,val in instances.items():
        if 'T-nut' not in val['part']:continue
        frame=np.array(val['transform']);axis=frame[:3,1];offset=frame[:3,3];matches=[]
        for key in rails:
            ref=np.array(instances[key]['transform']);relative=ref[:3,:3].T@(offset-ref[:3,3]);
            if 0<relative[0]<400 and abs(ref[:3,0]@axis)>.99 and np.max(abs(relative[1:]))<10:matches.append((key,relative[0]))
        assert len(matches)==1,(ident,matches)
        key,along=matches[0];nuts[key].append((along,ident))
    for key in rails:
        scope=key+'_loaded';put(key,scope);direction=np.array(instances[key]['transform'])[:3,0].tolist()
        for _,ident in sorted(nuts[key],reverse=True):put(ident,scope,direction)
        mount(scope)
    for key in ['carousel','stage']:
        name=key+'_rotor';put(key+'_horn',name);put('wheel' if key=='carousel' else 'swing',name)
        for idx in range(4):put(key+'_flange_'+str(idx),name)
        if key=='stage':
            put('funnel_bridge',name)
            for idx in range(2):put(f'bridge_bolt_{idx}_nut',name);put(f'bridge_bolt_{idx}',name)
    for ident in ['feed_motor','feed_horn','feed_screw']+[f'feed_flange_{idx}' for idx in range(4)]:put(ident,'feeder_rotor')
    for step in original:
        if not step['add']:
            if step.get('mount')=='weigh_module':mount('weigh_module')
            continue
        ident=step['add'][0]
        if ident in used:continue
        if ident in ['flask','funnel'] or ident.startswith(('measure_','reserve_')) or ident.endswith('_cup'):continue
        if ident in ['carousel_servo','stage_servo']:
            tag=ident.split('_')[0]
            for idx in range(2):put(f'{tag}_ear_{idx}_nut',travel=(1,0,0) if idx==0 else (-1,0,0))
        if ident.startswith('arm:'):
            arm=ident.split(':')[1]
            for idx in range(2):put(f'{arm}_hold_{idx}_lock',travel=(1,0,0) if idx==0 else (-1,0,0))
        if ident=='feed_ear_0_nut':mount('feeder_rotor',(1,0,0))
        put(ident,step['scope'])
        if ident in ['stage_guide','carousel_guide']:mount(ident.split('_')[0]+'_rotor')
    for ident in instances:
        if ident not in used:put(ident)
    assert used==set(instances)|{'arm:pourer','arm:transfer'}
    return output
