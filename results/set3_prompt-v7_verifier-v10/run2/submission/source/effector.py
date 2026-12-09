import math

import benchcad as cad
from benchcad import *
from layout import GRIP_H
from motion import base


def along_x(shape):
    result=shape.copy();result.rotate(V(),V(1,1,1),120);return result


def section_x(ax,ay,az,width,height):
    points=[V(ax,ay+sy*width/2,az+sz*height/2) for sy,sz in [(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]]
    return Part.makePolygon(points)


def funnel_section(width,depth,elevation,centre):
    xx,yy=centre;points=[V(xx+sx*width/2,yy+sy*depth/2,elevation) for sx,sy in [(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]];return Part.makePolygon(points)


def feeder():
    xx,yy,zz=-281,395,190;shaft=np.array([1,0,0]);origin=np.array([xx,yy,zz]);matrix=oriented(origin,shaft,[0,1,0]);cad.scope='metering_unit'
    shelf=box(16,-43,-20,19,69,5);wall=box(18,-41,-166,15,63,147);foot=box(3,-39,-170,76,58,4.4)
    ledge=along_x(subtract(box(-40,-12,20,60,24,7.3),box(-30.3,-10.2,19,40.6,20.4,10)))
    stanchion=unite(shelf,wall,foot,ledge,box(22,-40,-16,5,56,4.3))
    holepair=[(-34.3,-4.95),(14.3,4.95)]
    for ay,az in holepair:
        stanchion=subtract(stanchion,along_x(cylinder(ay,az,14,1.7,14)),along_x(hexagon(ay,az,16.9,5.67,4.25)))
    block=along_x(box(-21,-21,62.,42,42,78.))
    airway=along_x(cylinder(0,0,61,15,80));block=subtract(block,airway,box(71,-11,5,30,22,18),box(119,-13,-23,19,26,18))
    stand=unite(stanchion,box(20,-18,-35,61,36,8),box(30,-18,-45,42,36,17),box(68,-33,-40,16,66,15));stand=subtract(stand,*[hole(ax,-24,2.75) for ax in [9,70]],cylinder(70,-24,-166,5,109))
    for ay in [-26,26]:stand=subtract(stand,cylinder(76,ay,-43,2.75,19),hexagon(76,ay,-35.7,8.18,4.71),box(71.26,ay if ay>0 else -34,-35.7,9.48,8,4.72))
    stand=unite(stand,*[subtract(cylinder(ax,-24,-165.7,6.6,2.1),hole(ax,-24,2.75)) for ax in [9,70]])
    printed('meter_body',stand,(0,1,0));place('meter_body','meter_body',transform(*origin));place('auger_motor','actuators/Feetech_FB5311M-360',matrix,(-1,0,0))
    for index,(ay,az) in enumerate(holepair):nutted('meterear'+str(index),3,16,origin+[31.3,ay,az],shaft,10.4,['auger_motor','meter_body'])
    place('auger_horn','actuators/disc_horn_25T_aluminium',matrix@transform(-.012,0,41.5))
    wires=[];pitch=20.;turns=3.55
    for angle in np.linspace(0,turns*2*math.pi,66):
        level=17+pitch*angle/(2*math.pi);points=[V(rr*math.cos(angle),rr*math.sin(angle),level+dz) for rr,dz in [(6.7,0),(14,0),(14,2.6),(6.7,2.6),(6.7,0)]];wires.append(Part.makePolygon(points))
    helix=Part.makeHelix(pitch,turns*pitch,6.7);helix.translate(V(0,0,17));flight=Part.Wire(helix.Edges).makePipeShell([wires[0]],True,True)
    pattern=[(sx*7/math.sqrt(2),sy*7/math.sqrt(2)) for sx in [-1,1] for sy in [-1,1]]
    sidehole=Part.makeCylinder(1.7,15,V(0,2,5.5),V(0,1,0));flange=hexagon(0,0,0,24,10);flange=subtract(flange,sidehole,box(-2.83,4.7,2.2,5.66,4.2,9),*[hole(ax,ay,1.7) for ax,ay in pattern]);printed('meter_dog',flange);place('meter_dog','meter_dog',matrix@transform(0,0,46),(-1,0,0));bolts=[]
    for index,(ay,az) in enumerate(pattern):
        bolt='meterdisc'+str(index);screw(bolt,3,12,origin+[56,ay,az],shaft,'auger_horn','tapped',['meter_dog']);bolts.append(bolt)
    sleeve=subtract(cylinder(0,0,1,16.7,14),hexagon(0,0,0,24.45,10),box(-20,15.6,0,40,5,11),sidehole,Part.makeCylinder(1.7,5,V(0,13,5.5),V(0,1,0)),*[cylinder(ax,ay,9.9,3.05,3.5) for ax,ay in pattern]);rotor=unite(sleeve,cylinder(0,0,14.8,7.5,77.1),flight)
    if rotor.Volume<19500:raise ValueError('Flight union did not survive')
    printed('meter_screw',rotor,(1,0,0));place('meter_screw','meter_screw',matrix@transform(0,0,46),(-1,0,0));nutted('dogpin',3,12,origin+[51.5,0,15.6],UP,6.7,['meter_screw','meter_dog'],True)
    basin=Part.makeLoft([funnel_section(36,28,0,(0,0)),funnel_section(70,62,42,(0,0))],True);neck=box(-17.9,-13.9,-4,35.8,27.8,5)
    basin=subtract(unite(basin,neck),Part.makeLoft([funnel_section(29,21,-5,(0,0)),funnel_section(30,22,1,(0,0)),funnel_section(66,58,43,(0,0))],True));printed('feed_bin',basin)
    collar=subtract(box(65,-17,21,42,34,6),box(67.65,-14.4,20,36.7,28.8,8));block=unite(block,collar,box(65,-32,-25,22,64,4));block=subtract(block,*[hole(76,ay,2.75) for ay in [-26,26]])
    printed('meter_tube',block);place('meter_tube','meter_tube',transform(*origin),(-1,0,0))
    for index,ay in enumerate([-26,26]):nutted('tubetab'+str(index),5,20,origin+[76,ay,-21],UP,10,['meter_tube','meter_body'])
    place('feed_bin','feed_bin',transform(xx+86,yy,zz+27));held('feed_bin','meter_tube','slot');drive('auger','meter_body',origin,shaft,['meter_screw','meter_dog','dogpin','dogpin_N','auger_horn',*bolts]);cad.scope='bench';mount('metering_unit')
    for index,ax in enumerate([9,70]):tnut('metertab'+str(index),5,12,origin+[ax,-24,-163.6],UP,6.4,['meter_body'],[1,0,0])


def fingers():
    gx,gy,gz=-7.9,-.218121,-98.1274
    def pad(sign):
        radius=28.;sag=12.;outline=[]
        for ax in np.linspace(-sag,sag,15):outline.append((gx+sign*math.sqrt(radius**2-ax**2),gz+ax))
        outline.extend([(gx+sign*34,gz+sag),(gx+sign*34,gz-sag)])
        vertices=[V(ax,gy-9,az) for ax,az in outline];return Part.Face(Part.makePolygon(vertices+vertices[:1])).extrude(V(0,18,0))
    fixed_mount=subtract(cylinder(0,0,-4.6,12,4.6),hole(0,0,2.05),*[hole(sx*4.95,sy*4.95,1.65) for sx in [-1,1] for sy in [-1,1]])
    bottom=gx-GRIP_H;pad_lower=box(bottom-4.6,gy-8.2,gz+13.5,4.6,16.4,37)
    back=unite(fixed_mount,box(-49,-8,-6,42,16,3),box(bottom-4.6,-8,-60,6,16,56),pad_lower);printed('fixed_cheek',back,(0,1,0))
    movable_mount=subtract(cylinder(0,0,-4.8,10,4.8),hole(0,0,1.65),*[hole(sx*4.95,sy*4.95,1.65) for sx in [-1,1] for sy in [-1,1]])
    fixed_to_jaw=transform(20.2,18.8,-23.4,rot=Rotation.from_euler('x',90,degrees=True).as_matrix());inverse=np.linalg.inv(fixed_to_jaw);conv=App.Matrix();conv.A=inverse.ravel().tolist()
    top=gx+74-GRIP_H;upper=unite(box(top,gy-9,gz+17,5,18,31),box(top,gy-8,gz+41,5,29,8),box(top,16,gz+41,5,6,39));movingpad=upper.transformGeometry(conv)
    side=unite(movable_mount,box(2,-9,-3.2,10.8,16,4.7),movingpad);printed('swing_cheek',side,(1,0,0))
    for arm in ['pourer','transfer']:arms[arm]=dict(base_transform=base(arm).tolist(),jaws=[dict(part='fixed_cheek',link='gripper',transform=np.eye(4).tolist()),dict(part='swing_cheek',link='moving_jaw',transform=np.eye(4).tolist())])
