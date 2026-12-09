import csv
import json
import math
import os
from collections import Counter
from pathlib import Path

import FreeCAD as App
import Part
import MeshPart
from layout import BASE, DEV, FILL, FUNNEL, OUT, PICK, ROOT, SCALE, SOAP, WATER, np, rz, transform
from scipy.spatial.transform import Rotation

Vec = App.Vector
manifest = json.loads((ROOT/'library/library_manifest.json').read_text())['parts']
instances, prints, joints, locators, steps, mechanisms = {}, {}, [], [], [], {}
stock = {key.split('/')[-1]:key for key in manifest}
counts = Counter()
scope = 'bench'

def box(x0,y0,z0,dx,dy,dz):
    return Part.makeBox(dx,dy,dz,Vec(x0,y0,z0))

def cylinder(x0,y0,z0,radius,height):
    return Part.makeCylinder(radius,height,Vec(x0,y0,z0))

def union(*shapes):
    return shapes[0].multiFuse(list(shapes[1:])).removeSplitter() if len(shapes)>1 else shapes[0]

def hole(shape,x0,y0,z0,radius,height):
    return shape.cut(cylinder(x0,y0,z0,radius,height))

def ring(x0,y0,z0,outer,inner,height):
    return hole(cylinder(x0,y0,z0,outer,height),x0,y0,z0-1,inner,height+2)

def plate(x0,y0,z0,dx,dy,dz,holes):
    result=box(x0,y0,z0,dx,dy,dz)
    for xpos,ypos,radius in holes: result=hole(result,xpos,ypos,z0-1,radius,dz+2)
    return result

def axisrotation(vector):
    return np.array(App.Rotation(Vec(0,0,1),Vec(*vector)).toMatrix().A).reshape(4,4)[:3,:3]

def make_part(name,shape,up=(0,0,1),material='PLA',infill=60):
    shape=shape.removeSplitter()
    assert shape.isValid() and len(shape.Solids)==1,(name,shape.isValid(),len(shape.Solids))
    prints[name]=dict(material=material,infill_pct=infill,print_up=list(up))
    shape.exportStep(str(OUT/'parts'/f'{name}.step'))
    shape=shape.copy(); shape.Placement=App.Placement(Vec(0,0,0),App.Rotation(Vec(*up),Vec(0,0,1))).multiply(shape.Placement)
    shape.translate(Vec(0,0,-shape.BoundBox.ZMin))
    mesh=MeshPart.meshFromShape(Shape=shape,LinearDeflection=.035,AngularDeflection=.14,Relative=False)
    mesh.write(str(OUT/'parts'/f'{name}_print.stl'))
    return name

def add(ident,part,position,rot=None,travel=(0,0,-1),delay=False):
    key=stock.get(part,part)
    assert ident not in instances and (key in manifest or key in prints), (ident,key)
    instances[ident]=dict(id=ident,part=key,transform=transform(position,rot).tolist())
    counts[key]+=1
    if not delay: sequence(ident,travel)
    return ident

def sequence(ident,travel=(0,0,-1)):
    steps.append(dict(name='Install '+ident,scope=scope,add=[ident],insert_dir={ident:np.asarray(travel,dtype=float).tolist()}))

def mount(name,travel=(0,0,-1)):
    steps.append(dict(name='Dock '+name,scope='bench',mount=name,add=[],insert_dir={name:list(travel)}))

def locate(item,seat,feature='pocket',transport='restrained'):
    locators.append([item,seat,feature,'0 0 1',transport])

def screw(ident,diam,length,head,receiver,kind,clamp,axis=(0,0,1),retention='n/a'):
    add(ident,f'SHCS_ISO4762_M{diam}x{length}',head,axisrotation(axis),travel=-np.array(axis))
    joints.append([ident,receiver,kind,clamp,retention])

def railbolt(ident,diam,length,head,clamp,face,axis=(0,0,1),rail_y=False):
    receiver=ident+'_slide'; axis=np.array(axis)
    along=np.array([0,1,0]) if rail_y or abs(axis[0])==1 else np.array([1,0,0])
    orientation=np.column_stack((np.cross(along,axis),along,axis))
    add(receiver,f'T-nut_2020_drop-in_M{diam}',np.array(face)-1.8*axis,orientation,travel=along)
    screw(ident,diam,length,head,receiver,'tnut',clamp,axis)

def nut(ident,diam,face,nyloc=False,axis=(0,0,1)):
    return add(ident,('nyloc_nut_DIN985' if nyloc else 'hex_nut_ISO4032')+f'_M{diam}',face,axisrotation(axis),travel=axis)

def print_at(ident,shape,position,**options):
    return add(ident,make_part(ident,shape,**options),position)

RAIL='2020_extrusion_400mm'
DRIVE='FlashHobby_M45CHW'
HORN='disc_horn_25T_aluminium'
BEAKER='beaker_100mL_PP_EISCO'
spines=[-267.,-145.,145.,350.]

def frame():
    for name,xpos in [('left',-400),('right',0)]: add('rear_'+name,RAIL,(xpos,370,10))
    for index,xpos in enumerate(spines):
        add(f'spine_{index}',RAIL,(xpos,-40,10),rz(90))
    for index,xpos in enumerate([-270,-220,350]): add(f'clamp_{index}','BESSEY_CM34DR_C-clamp',(xpos,410,0),travel=(0,-1,0))
    for index,xpos in enumerate(spines):
        bracket=f'elbow_{index}';add(bracket,'2020_inside_corner_bracket',(xpos+10,360,0))
        railbolt(bracket+'_aft',5,8,(xpos+22,357,10),bracket,(xpos+22,360,10),(0,-1,0))
        railbolt(bracket+'_side',5,8,(xpos+13,348,10),bracket,(xpos+10,348,10),(1,0,0))
    for side,xpos in [('left',-400),('right',0)]: add('cross_'+side,RAIL,(xpos,18,30))
    for index,xpos in enumerate(spines):
        side=1 if index<2 else -1
        name='cross_clip_'+str(index)
        cross_x=xpos+side*23
        shape=union(box(-10 if side>0 else -33,-14,20,43,24,3),box(-10,-33,0,20,23,3),box(-10,-14,0,20,4,23))
        shape=hole(hole(shape,side*23,0,19,2.75,6),0,-23,-1,2.75,6)
        print_at(name,shape,(xpos,18,20))
        railbolt(name+'_top',5,8,(cross_x,18,43),name,(cross_x,18,40))
        railbolt(name+'_foot',5,8,(xpos,-5,23),name,(xpos,-5,20),rail_y=True)
    for rail_y,rail_z,ident,length in [(370,20,'aft_splice',20),(18,40,'nose_splice',20)]:
        h=14.4
        tab=plate(-25,-9,0,50,18,h,[(-15,0,2.25),(15,0,2.25)])
        print_at(ident,tab,(0,rail_y,rail_z))
        for idx,off in enumerate([-15,15]):railbolt(ident+'_'+str(idx),4,length,(off,rail_y,rail_z+h),ident,(off,rail_y,rail_z))

def arms():
    for arm,base in BASE.items():
        xpos,ypos=base[:2,3]; name='shoe_'+arm
        foot=box(-54,-60,0,108,106,12)
        for off in [-41,370-ypos]:
            foot=hole(foot,0,off,-1,2.75,14)
            foot=hole(foot,0,off,6,4.65,8)
        bolts=[]
        for dx in [-35.28,35.28]:
            for dy in [-13.57,-5.78]:
                if dy==-5.78: continue
                bolts.append((dx,dy))
        for dx,dy in bolts:
            foot=union(foot,cylinder(dx,dy,11.9,5,2.5))
            foot=hole(foot,dx,dy,-1,1.7,17)
            foot=foot.cut(box(-55 if dx<0 else dx-3.25,dy-2.83,9.4,55+dx+3.25 if dx<0 else 59-dx,5.66,2.5))
        print_at(name,foot,(xpos,ypos,20))
        for index,off in enumerate([-41,41]):
            if off>0: continue
            railbolt(arm+'_shoe_front',5,12,(xpos,ypos+off,26),name,(xpos,ypos+off,20),rail_y=True)
        # The aft end is tied down to the transverse rail, rather than an overhanging spine.
        railbolt(arm+'_shoe_rear',5,12,(xpos,370,26),name,(xpos,370,20))
        sequence('arm:'+arm)
        for index,(dx,dy) in enumerate(bolts):
            ident=f'{arm}_hold_{index}'; xp,yp=xpos+dx,ypos+dy
            rec=nut(ident+'_lock',3,(xp,yp,29.5))
            screw(ident,3,20,(xp,yp,49.5),rec,'nut',f'arm:{arm};{name}',retention='pocket')

def scale():
    global scope
    scope='weigh_module'
    sx=SCALE[0]
    pad=union(box(-66.7,-50,-4,38.7,23,4),box(-65,-31,-4,32,40,4),box(-65,-10,0,32,20,4.3))
    for xpos in [-59,-38]: pad=hole(pad,xpos,-40,-6,2.75,10)
    for xpos in [-57.5,-42.5]:
        pad=hole(pad,xpos,0,-6,2.25,13);pad=hole(pad,xpos,0,-5,4,5)
    print_at('scale_pedestal',pad,(sx,58,44))
    add('cell','load_cell_1kg_bar',(sx-25,58,48.3))
    for index,xpos in enumerate([-57.5,-42.5]):
        screw('cell_fixed_'+str(index),4,12,(sx+xpos,58,44),'cell','tapped','scale_pedestal',(0,0,-1))
    pan=union(cylinder(0,0,0,34.5,11),ring(0,0,11,34.5,29.9,8))
    for xpos in [-7.5,7.5]:
        pan=hole(pan,xpos,0,-1,2.25,14);pan=hole(pan,xpos,0,1,3.85,14)
    print_at('pan',pan,(sx,58,61))
    for index,xpos in enumerate([-7.5,7.5]): screw('cell_live_'+str(index),4,8,(sx+xpos,58,62),'cell','tapped','pan')
    scope='bench';mount('weigh_module')
    for index,xpos in enumerate([-59,-38]):railbolt('scale_rail_'+str(index),5,10,(sx+xpos,18,44),'scale_pedestal',(sx+xpos,18,40))

def stock_rack():
    base=box(-35,-11,0,230,29,10)
    for point in [DEV,WATER,SOAP]:
        xpos,ypos=point[:2]-[200,18]
        base=union(base,box(xpos-12,5,0,24,ypos-5,10),cylinder(xpos,ypos,0,33,10),ring(xpos,ypos,10,33,28.65,8))
    base=base.cut(box(115,-15,-1,46,26,9.5))
    for xpos in [-20,170]: base=hole(base,xpos,0,-1,2.25,12);base=hole(base,xpos,0,2.4,4.0,9)
    print_at('rack',base,(200,18,40))
    for index,xpos in enumerate([180,370]):railbolt('rack_bolt_'+str(index),4,8,(xpos,18,42.4),'rack',(xpos,18,40))

def cradle(tag,xpos,ypos,servo_z,foot_z,rail_y=True):
    height=servo_z-foot_z
    local=box(-59,-63,0,118,126,height+43)
    local=local.cut(box(-51.2,-51.2,height+43-1.5,102.4,102.4,4))
    local=local.cut(box(-37.9,-10.4,height+27.25,56,20.8,100))
    local=local.cut(box(-30.4,-10.4,height,40.8,20.8,90))
    for dx in [-33,33]:
        for dy in [-31,31]: local=hole(local,dx,dy,-1,13,height+50)
    dock_y=[76,97] if tag=='carousel' else [-76,76]
    local=union(local,box(-11,59,0,22,47 if tag=='carousel' else 27,6))
    if tag=='stage':local=union(local,box(-11,-86,0,22,27,6))
    if tag=='carousel':local=local.cut(box(-60,-64,-1,120,59,30.0))
    for dy in dock_y:
        local=hole(local,0,dy,-1,2.75,100);local=hole(local,0,dy,6,5,100)
    for dx,dy in [(-34.3,-4.95),(14.3,4.95)]:
        local=hole(local,dx,dy,height+15,1.75,30)
        local=local.cut(box(-60 if dx<0 else dx-3.3,dy-2.82,height+17.2,60+dx+3.3 if dx<0 else 64-dx,5.64,4.1))
    print_at(tag+'_base',local,(xpos,ypos,foot_z))
    for idx,dy in enumerate(dock_y):railbolt(tag+'_dock_'+str(idx),4 if tag=='stage' else 5,12,(xpos,ypos+dy,foot_z+6),tag+'_base',(xpos,ypos+dy,foot_z),rail_y=rail_y)
    servo=add(tag+'_servo',DRIVE,(xpos,ypos,servo_z))
    for idx,(dx,dy) in enumerate([(-34.3,-4.95),(14.3,4.95)]):
        ident=tag+'_ear_'+str(idx);rec=nut(ident+'_nut',3,(xpos+dx,ypos+dy,servo_z+17.3),True)
        screw(ident,3,16,(xpos+dx,ypos+dy,servo_z+31.3),rec,'nyloc',servo+';'+tag+'_base',retention='pocket')
    bearing=add(tag+'_guide','lazy_susan_4in',(xpos,ypos,servo_z+41.5));locate(bearing,tag+'_base')
    horn=add(tag+'_horn',HORN,(xpos-.01218,ypos,servo_z+41.5))
    return servo,horn,servo_z+46,servo_z+50.9

def flange(shape,seat=6):
    for dx in [-4.95,4.95]:
        for dy in [-4.95,4.95]:
            shape=hole(shape,dx,dy,-1,1.7,18);shape=hole(shape,dx,dy,seat,3,13)
    return shape

def flange_bolts(tag,part,horn,origin,length=8):
    ids=[]
    for idx,(dx,dy) in enumerate([(-4.95,-4.95),(-4.95,4.95),(4.95,-4.95),(4.95,4.95)]):
        ident=tag+'_flange_'+str(idx);screw(ident,3,length,np.array(origin)+[dx,dy,length-2],horn,'tapped',part);ids.append(ident)
    return ids

def turntables():
    for tag,xpos,ypos,servo_z,moving in [('carousel',-267,55,29,'wheel'),('stage',350,250,24,'swing')]:
        servo,horn,top,guide_top=cradle(tag,xpos,ypos,servo_z,20)
        if tag=='carousel':
            hbase=PICK[2]-top
            base=union(cylinder(0,0,0,16,5),cylinder(0,0,4.9,99,hbase-4.9))
            for dx,dy in [(64,0),(0,64),(-64,0),(0,-64)]:base=union(base,ring(dx,dy,hbase,33.5,28.65,9))
        else:
            hbase=FILL[2]-top
            base=union(cylinder(0,0,0,18,5),cylinder(0,0,4.9,53,hbase-4.9),box(-43,-65,4.9,86,70,hbase-4.9),cylinder(0,-65,4.9,48,hbase-4.9),ring(0,-65,hbase,47,43.15,12))
            base=union(base,box(-25,-137,4.9,50,47,hbase-4.9))
            for dx in [-18,18]:base=hole(base,dx,-123,0,1.7,20)
        base=flange(base,10 if tag=='carousel' else 6)
        print_at(moving,base,(xpos,ypos,top),infill=100)
        bolts=flange_bolts(tag,moving,horn,(xpos,ypos,top),12 if tag=='carousel' else 8)
        mechanisms[tag]=dict(type='revolute',base=tag+'_base',axis_point=[xpos,ypos,top],axis_dir=[0,0,1],moving=[moving,horn]+bolts)

def liquids():
    for ident,point,seat in [('measure_1',[-267,119,PICK[2]],'wheel'),('measure_2',[-267,-9,PICK[2]],'wheel'),('reserve_3',[-331,55,PICK[2]],'wheel'),('reserve_4',PICK,'wheel'),('developer_cup',DEV,'rack'),('water_cup',WATER,'rack'),('soap_cup',SOAP,'rack')]:
        add(ident,BEAKER,point);locate(ident,seat,'ring','removed')
    add('flask','erlenmeyer_250mL_glass',FILL);locate('flask','swing','ring','removed')
    add('funnel','funnel_EISCO_4in_PP',FUNNEL-[0,0,104]);locate('funnel','funnel_bridge','ring','removed')

def write_csv(name,header,rows):
    with (OUT/name).open('w',newline='') as file:
        writer=csv.writer(file);writer.writerow(header.split(','));writer.writerows(rows)

def write(arminfo):
    for key,count in counts.items():
        if key in manifest and count>manifest[key]['qty_available']:print('OVER BUDGET',key,count)
    (OUT/'assembly.json').write_text(json.dumps(dict(units='mm',printed_parts=prints,instances=list(instances.values()),arms=arminfo,mechanisms=mechanisms),indent=2)+'\n')
    from sequence import build
    (OUT/'assembly_sequence.json').write_text(json.dumps(dict(steps=build(instances,steps)),indent=2)+'\n')
    write_csv('fasteners.csv','id,receiver,receiver_type,clamped,nut_retention',joints)
    write_csv('located.csv','part,locating_part,feature,lift_out_direction,transport',locators)

if __name__=='__main__':
    frame();arms();scale();stock_rack();turntables();liquids()
    import sys
    sys.modules['bench']=sys.modules[__name__]
    from accessories import augment
    write(augment())
