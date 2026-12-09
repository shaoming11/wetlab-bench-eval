import FreeCAD as App
import Part
from bench import BASE, FILL, HORN, Vec, add, box, cylinder, flange, hole, locate, make_part, mechanisms, np, nut, plate, print_at, railbolt, ring, rz, screw, transform, union

def x_cylinder(start,length,radius):
    return Part.makeCylinder(radius,length,Vec(start,0,0),Vec(1,0,0))

def square_wire(x0,x1,y0,y1,height):
    corners=[Vec(x0,y0,height),Vec(x1,y0,height),Vec(x1,y1,height),Vec(x0,y1,height)]
    return Part.makePolygon(corners+[corners[0]])

def feed():
    origin=np.array([-385.,-9.,194.]);rot=np.array([[0,0,1],[1,0,0],[0,1,0]])
    shell=x_cylinder(10,122,17.5).cut(x_cylinder(9,124,14))
    shell=shell.cut(box(34,-10,0,29,20,40)).cut(box(109,-10,-20,18,20,21))
    outer=Part.makeLoft([square_wire(31,66,-13,13,10),square_wire(12,84,-33,33,66)],True)
    inner=Part.makeLoft([square_wire(34,63,-10,10,8),square_wire(15,81,-30,30,66.01)],True)
    trough=union(shell,outer.cut(inner)).cut(x_cylinder(9,124,14))
    outlet=box(106,-13,-23,24,26,13).cut(box(109,-10,-24,18,20,15))
    trough=union(trough,outlet).cut(x_cylinder(9,124,14))
    tower=union(box(-14,-20,-154,34,62,9),box(-10,-17,-147,25,45,142),box(-14,-44,-16,31,65,36))
    tower=tower.cut(x_cylinder(-16,34,15)).cut(box(-47,-31,-10.5,42,42,21))
    tower=tower.cut(box(-47,-38,-10.5,33,56,21))
    yoke=union(box(-14.7,-42,-16,6,64,32),box(-14.7,-42,-16,10,4.3,32),box(-14.7,17.6,-16,10,4.4,32))
    yoke=yoke.cut(box(-15,-30.35,-10.35,8,40.7,20.7)).cut(x_cylinder(-16,10,14.0))
    for side_y,side_z in [(-34.3,-4.95),(14.3,4.95)]:
        yoke=yoke.cut(Part.makeCylinder(1.7,9,Vec(-16,side_y,side_z),Vec(1,0,0)))
        tower=tower.cut(Part.makeCylinder(4.3,38,Vec(-18,side_y,side_z),Vec(1,0,0)))
    tower=union(tower,yoke)
    for xpos in [-7,14]:
        tower=hole(tower,xpos,27,-155,2.75,163);tower=hole(tower,xpos,27,-151,4.7,158)
    housing=union(tower,trough)
    print_at('feeder_shell',housing,origin,up=(0,0,1))
    for idx,dx in enumerate([-7,14]):railbolt('feed_foot_'+str(idx),5,8,origin+[dx,27,-151],'feeder_shell',origin+[dx,27,-154])
    servo_origin=origin-rot@[0,0,46.];servo=add('feed_motor','Feetech_FB5311M-360',servo_origin,rot,travel=(1,0,0))
    for idx,(dy,dz) in enumerate([(-34.3,-4.95),(14.3,4.95)]):
        name=f'feed_ear_{idx}'; rec=nut(name+'_nut',3,origin+[-4.7,dy,dz],True,axis=(-1,0,0))
        screw(name,3,16,origin+[-18.7,dy,dz],rec,'nyloc','feed_motor;feeder_shell',axis=(-1,0,0),retention='driver')
    horn=add('feed_horn',HORN,origin-rot@[.01218,0,4.5],rot,travel=(-1,0,0))
    rotor=union(cylinder(0,0,0,12.5,6),cylinder(0,0,5,4,6),Part.makeCone(4,4.9,3,Vec(0,0,10.9)),cylinder(0,0,13.8,4.9,27.2),cylinder(0,0,40,6,89))
    rail=Part.makeHelix(16,83.2,8)
    corners=[Vec(5.2,0,0),Vec(13,0,0),Vec(13,0,2.5),Vec(5.2,0,2.5)]
    flight=Part.Wire(rail.Edges).makePipeShell([Part.makePolygon(corners+[corners[0]])],True,True)
    flight.translate(Vec(0,0,40.4));rotor=union(rotor,flight)
    for dx in [-4.95,4.95]:
        for dy in [-4.95,4.95]: rotor=hole(rotor,dx,dy,-1,1.7,8)
    part=add('feed_screw',make_part('feed_screw',rotor,up=(1,0,0),infill=100),origin,rot,travel=(-1,0,0))
    bolts=[]
    for idx,(dx,dy) in enumerate([(-4.95,-4.95),(4.95,4.95),(-4.95,4.95),(4.95,-4.95)]):
        name=f'feed_flange_{idx}';screw(name,3,8,origin+rot@[dx,dy,6],horn,'tapped',part,axis=(1,0,0));bolts.append(name)
    mechanisms['auger']=dict(type='revolute',base='feeder_shell',axis_point=origin.tolist(),axis_dir=[1,0,0],moving=[part,horn]+bolts)

def electronics():
    cradle=union(box(-3,-3,0,206,96,5),box(-3,-3,4,206,96,12).cut(box(-.5,-.5,3,201,91,15)))
    for dy in [-13,103]:
        cradle=union(cradle,box(90,-19 if dy<0 else 88,0,20,21,5));cradle=hole(cradle,100,dy,-1,1.7,7)
    for xpos in [24,176]:
        cradle=union(cradle,box(xpos-12,-69,0,24,69,4));cradle=hole(cradle,xpos,-60,-1,2.75,7)
    print_at('controller_tray',cradle,(-100,430,20))
    for idx,xpos in enumerate([-76,76]): railbolt('enclosure_'+str(idx),5,10,(xpos,370,24),'controller_tray',(xpos,370,20))
    add('controller','EL-02_electronics_box_ABS',(-100,430,25));locate('controller','controller_tray',transport='removed')
    bridge=union(box(92,-8.5,0,16,5,62),box(92,93.5,0,16,5,62),box(92,-8.5,60.6,16,107,5),box(92,-19,0,16,14,4),box(92,94,0,16,15,4))
    for dy in [-13,103]:bridge=hole(bridge,100,dy,-1,1.7,6);bridge=hole(bridge,100,dy,2.5,3,3)
    print_at('box_bail',bridge,(-100,430,25),up=(1,0,0))
    for idx,dy in enumerate([-13,103]):
        tag=f'box_bail_{idx}';rec=nut(tag+'_nut',3,(0,430+dy,16),True);screw(tag,3,12,(0,430+dy,27.5),rec,'nyloc','box_bail;controller_tray',retention='driver')

def guide():
    base=union(box(-24,-68,0,48,20,6),box(-12,-65,5,24,17,151),box(-12,-61,150,24,62,6),ring(0,0,150,23,18.0,6))
    base=hole(base,0,0,149,18,8).cut(Part.makeCone(18.0,19.6,6,Vec(0,0,150)))
    for dx in [-18,18]:base=hole(base,dx,-58,-1,1.7,8);base=hole(base,dx,-58,5,3.1,3)
    print_at('funnel_bridge',base,FILL,up=(1,0,0))
    mechanisms['stage']['moving'].append('funnel_bridge')
    for idx,dx in enumerate([-18,18]):
        ident=f'bridge_bolt_{idx}';rec=nut(ident+'_nut',3,FILL+[dx,-58,-10.5]);screw(ident,3,16,FILL+[dx,-58,5],rec,'nut','funnel_bridge;swing',retention='driver')
        mechanisms['stage']['moving'].extend([ident,rec])

def grip():
    armdata={}
    fixed=union(cylinder(0,0,-5,14.4,5),box(-27,-12,-9,34,24,6),box(-30,-12,-74,12,24,70),box(-34,-12,-101,13,24,34))
    moving=union(cylinder(0,0,-3,10.3,4.5),box(-8,-22,-2,16,20,3.5),box(-7,-23,-1,16,7,22),box(0,-80,13.5,14,62,11))
    for dx in [-4.95,4.95]:
        for dy in [-4.95,4.95]:
            fixed=hole(fixed,dx,dy,-12,1.7,15);moving=hole(moving,dx,dy,-4,1.7,8)
    fixed=hole(fixed,0,0,-12,3,15); moving=hole(moving,0,0,-4,2.1,8)
    def pad(sign):
        shell=Part.makeCylinder(34,18,Vec(0,-9,-100),Vec(0,1,0)).cut(Part.makeCylinder(28,20,Vec(0,-10,-100),Vec(0,1,0)))
        return shell.common(box(-35 if sign<0 else 23,-10,-118,12,20,38))
    fixed=union(fixed,pad(-1)).cut(Part.makeCylinder(28,40,Vec(0,-20,-100),Vec(0,1,0)))
    tip=pad(1);tip.translate(Vec(-20.2,-18.8,23.4));tip.rotate(Vec(0,0,0),Vec(1,0,0),-90)
    moving=union(moving,tip).cut(Part.makeCylinder(28,60,Vec(-20.2,-76.6,-10),Vec(0,0,1)))
    for label,shape,up in [('fixed_cup_jaw',fixed,(0,1,0)),('pivot_cup_jaw',moving,(0,0,1))]:make_part(label,shape,up=up,infill=100)
    for arm,pose in BASE.items():
        armdata[arm]=dict(base_transform=pose.tolist(),jaws=[dict(part=part,link=link,transform=np.eye(4).tolist()) for part,link in [('fixed_cup_jaw','gripper'),('pivot_cup_jaw','moving_jaw')]])
    return armdata

def augment():
    guide();electronics();feed();return grip()
