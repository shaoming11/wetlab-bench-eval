import itertools
from scipy.optimize import differential_evolution
from scene import *


def rotations():
    result=[]
    for order in itertools.permutations(range(3)):
        mat=np.eye(4);mat[:3,:3]=np.eye(3)[list(order)];mat[0,:3]*=np.linalg.det(mat[:3,:3]);result.append(mat)
    return result


def pack():
    from replay import Piece
    bodies={name:Piece(solid) for name,solid in links().items()};rng=np.random.default_rng(406);candidates=[]
    for index in range(9500):
        angles=np.array([rng.uniform(-1.8,1.8),rng.uniform(-1.68,1.68),rng.uniform(-1.64,1.65),rng.uniform(-1.6,1.6),rng.uniform(-2.65,2.75),.04]);size=np.ptp(folded_vertices(angles),axis=0)
        if np.min(size)<215:candidates.append((np.prod(size),angles))
    qfold=None
    for _,angles in sorted(candidates,key=lambda item:item[0]):
        transforms=fk(angles)
        for name,body in bodies.items():body.place(transforms[name])
        if all(first.distance(second)>3.5 for (i,first),(j,second) in itertools.combinations(enumerate(bodies.values()),2) if j>i+1):qfold=angles;break
    if qfold is None:raise RuntimeError('No nonintersecting fold found')
    groups={};small=[];rot=rotations();objects={}
    for ident,item in entries.items():
        mat=np.array(item['transform']);objects[ident]=apply(mat,hull(item['part']))
    for name in ['carousel','stage']:
        ids=[ident for ident in entries if ident.startswith(name+'_') and '_rail_' not in ident and '_hub_' not in ident and not ident.endswith('_race') and not ident.endswith('_horn')];groups[name+'_motor']=ids
        groups[name+'_output']=[name+'_horn',*([f'{name}_hub_{index}' for index in range(1,5)]),('turntable' if name=='carousel' else 'swing_plate')]
    groups['feed_motor']=[ident for ident in entries if ident.startswith('feeder_ear_')]+['feeder_body','feeder_servo'];groups['feed_hub']=['feeder_horn','feed_coupling']+[f'auger_disc_{index}' for index in range(1,5)]
    groups['nested_controller']=['box_cradle','controller'];used={ident for group in groups.values() for ident in group}
    for ident in entries:
        if ident not in used:groups[ident]=[ident]
    coordinates={name:np.vstack([objects[ident] for ident in ids]) for name,ids in groups.items()};fold=folded_vertices(qfold)
    for name in bases:coordinates['arm:'+name]=fold
    sizes={};padding=1.1
    for name,pts in coordinates.items():sizes[name]=[(index,apply(mat,pts).min(0),np.ptp(apply(mat,pts),axis=0)+padding) for index,mat in enumerate(rot)]
    bag=np.array([560.,360.,230.]);rng=np.random.default_rng(54);solution=None
    for attempt in range(200):
        spaces=[(np.zeros(3),bag-padding)];placements={}
        ordered=sorted(sizes,key=lambda name:-np.prod(sizes[name][0][2])**.56*max(sizes[name][0][2])**.85*(1 if attempt==0 else rng.uniform(.5,1.5)))
        for name in ordered:
            fits=[]
            for low,high in spaces:
                for rotation_id,minimum,size in sizes[name]:
                    top=low+size
                    if np.any(top>high+1e-7):continue
                    score=(np.prod(high-low-size+1)**.333 if attempt%3==0 else .02*np.prod(high-low)**.333)+low[2]*.85+low[1]*.18+top[2]*.55+low[0]*.04
                    fits.append((score,low,top,minimum,rotation_id))
            if not fits:break
            _,start,end,minimum,rotation_id=min(fits,key=lambda item:item[0]);mat=rot[rotation_id].copy();mat[:3,3]=start+padding-minimum;placements[name]=mat;remaining=[]
            for low,high in spaces:
                if np.any(start>=high-1e-8) or np.any(end<=low+1e-8):remaining.append((low,high));continue
                for axis in range(3):
                    if start[axis]>low[axis]+1:
                        new=high.copy();new[axis]=start[axis];remaining.append((low,new))
                    if end[axis]<high[axis]-1:
                        new=low.copy();new[axis]=end[axis];remaining.append((new,high))
            spaces=[]
            for low,high in sorted(remaining,key=lambda corners:-np.prod(corners[1]-corners[0])):
                if not any(np.all(low>=other_low-.001) and np.all(high<=other_high+.001) for other_low,other_high in spaces):spaces.append((low,high))
        if len(placements)==len(sizes):solution=placements;break
        if attempt==0:print('Failed at',name,len(placements),'of',len(sizes),flush=True)
    if not solution:raise RuntimeError('No verified packing')
    modules=[dict(name=name,instances=ids,packed_transform=solution[name].round(9).tolist()) for name,ids in groups.items()];arms={name:dict(q=qfold.tolist(),packed_base_transform=solution['arm:'+name].round(9).tolist()) for name in bases};(out/'modules.json').write_text(json.dumps(dict(modules=modules,arms=arms),indent=2))
    boxes=[np.array([apply(solution[name],pts).min(0),apply(solution[name],pts).max(0)]) for name,pts in coordinates.items()]; separation=min(np.max(np.maximum(left[0]-right[1],right[0]-left[1])) for left,right in itertools.combinations(boxes,2));margins=np.min([np.minimum(box[0],bag-box[1]) for box in boxes],axis=0);result=dict(box_clearance_by_axis_mm=margins.tolist(),min_interbox_gap_mm=separation,modules=len(modules),folded_arm_aabb_mm=np.ptp(fold,axis=0).tolist(),fold=qfold.tolist());(out/'evidence/travel.json').write_text(json.dumps(result,indent=2));print(result)


if __name__=='__main__':pack()
